"""Getting up after a fall (F): the table's limits, the StandUp sequence, the GUI key, and the full MuJoCo model."""
import os
os.environ.setdefault('SDL_VIDEODRIVER', 'dummy')
os.environ.setdefault('SDL_AUDIODRIVER', 'dummy')
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'ratbot'))
import espnow
import recovery as rc
import robot_view as rv
import squro_gait as sg
import stand_up as su
from leg_designs import BIOMIMETIC
from leg_detection import near_change_point
from test_stand_up import RESTING, FakeRobot
from test_leg_detection import HANGING, SQURO_WALLS
import test_startup_gui      # as a module: a TestCase imported by name would run here again
from test_startup_gui import FakeLink, key

TABLE = rc.RecoveryTable(BIOMIMETIC)
CAD_STANCE = json.loads((Path(sg.GAIT_DIR) / rc.RECOVERY_FILE).read_text())['stance']


def write_table(directory, **changes):
    table = json.loads((Path(sg.GAIT_DIR) / rc.RECOVERY_FILE).read_text())
    table.update(changes)
    (Path(directory) / 'table.json').write_text(json.dumps(table))
    return 'table.json'


class TableTests(unittest.TestCase):
    def test_the_table_keeps_the_leg_limits_and_ends_in_the_cad_stance(self):
        self.assertIsNone(rc.unsafe_reason(BIOMIMETIC, TABLE.frames))
        self.assertEqual(TABLE.frame_ms, 5.0)
        for got, want in zip(TABLE.frames[-1], CAD_STANCE):
            self.assertAlmostEqual(got, want, delta=0.1)     # a servo tick is 0.088 deg
        # The search's grid of conditions, per start (1.0: it stood in all of them).
        self.assertEqual(set(TABLE.stood), {'back', 'right side', 'left side'})

    def test_a_frame_past_a_change_point_does_not_load(self):
        frames = [list(f) for f in TABLE.frames]
        frames[100][1] = 0.0          # FL shoulder crank on the hip parallelogram's change point
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaisesRegex(ValueError, 'change point|own branch'):
                rc.RecoveryTable(BIOMIMETIC, write_table(d, frames=frames), d)

    def test_crossed_legs_do_not_load(self):
        frames = [list(f) for f in TABLE.frames]
        # FL reaching far back and BL far forward: the legs of one side cross.
        frames[200][0:2], frames[200][4:6] = [126.0, 153.0], [-126.0, 27.0]
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(ValueError):
                rc.RecoveryTable(BIOMIMETIC, write_table(d, frames=frames), d)

    def test_a_table_for_another_servo_gain_does_not_load(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaisesRegex(ValueError, 'P gain'):
                rc.RecoveryTable(BIOMIMETIC, write_table(d, p_gain=800), d)


class SequenceTests(unittest.TestCase):
    def drive(self, sequence, robot, clock, seconds, dt=0.005):
        for _ in range(round(seconds / dt)):
            while robot.replies:
                sequence.feed(robot.replies.pop(0))
            sequence.update()
            clock[0] += dt

    def test_get_up_reads_the_legs_plays_every_frame_then_stands(self):
        clock = [0.0]
        robot = FakeRobot(list(RESTING))
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: clock[0])
        self.assertTrue(sequence.get_up(TABLE))
        self.drive(sequence, robot, clock, TABLE.duration_s + 10.0)
        self.assertEqual(sequence.stage, 'standing', sequence.error)
        self.assertEqual(robot.caps, [su.FULL_PWM])        # full output before torque
        for got, want in zip(robot.armed, RESTING):        # armed where the legs were
            self.assertAlmostEqual(got, want, delta=1e-6)
        moves = robot.moves
        frames = [p for p, ms in moves if ms == 0]
        self.assertEqual(frames, TABLE.frames)              # every frame, in order, move time 0
        first = next(i for i, (_, ms) in enumerate(moves) if ms == 0)
        ease, rise = moves[:first], moves[first + len(frames):]
        self.assertTrue(ease and all(ms == su.STEP_MS for _, ms in ease))
        self.assertEqual(ease[-1][0], TABLE.frames[0])
        for got, want in zip(rise[-1][0], sg.standing_positions(BIOMIMETIC)):
            self.assertAlmostEqual(got, want, delta=0.05)
        # The motion and the rise keep every leg limit. The ease starts where the
        # legs lay (RESTING folds the front knees to 25 deg, unpowered), so it
        # keeps its branch and the change points (plan_ease) and only unfolds.
        self.assertIsNone(rc.unsafe_reason(BIOMIMETIC, frames + [p for p, _ in rise]))
        folds = [sg.table_margins(BIOMIMETIC, [p])['fold'] for p, _ in ease]
        self.assertGreaterEqual(min(folds), sg.table_margins(BIOMIMETIC, [RESTING])['fold'] - 0.5)
        for positions, _ in ease:
            for leg, solver in enumerate(BIOMIMETIC.leg_solvers()):
                self.assertFalse(near_change_point(solver, *positions[leg * 2: leg * 2 + 2]))

    def test_every_command_fits_in_one_controller_packet(self):
        # The ease's computed angles once went out as str() (123.38719999999999),
        # 128 characters a command: the controller split them, and the robot read
        # the tail as goals for FL/FR, throwing FR shoulder 134 deg.
        with patch('serial.Serial') as port:
            link = espnow.q8_espnow('mock')
            link.turn_offsets = [-2, 2, -2, 2, -2, 2, -2, 2]
            clock = [0.0]
            robot = FakeRobot(list(RESTING))
            follow = robot.move_all
            robot.move_all = lambda p, ms, record: link.move_all(p, ms, record) and follow(p, ms, record)
            sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: clock[0])
            sequence.get_up(TABLE)
            self.drive(sequence, robot, clock, TABLE.duration_s + 10.0)
            commands = [c[0][0].decode() for c in port.return_value.write.call_args_list]
        self.assertEqual(sequence.stage, 'standing', sequence.error)
        self.assertEqual(len(commands), len(robot.moves))
        self.assertLessEqual(max(len(c) - 1 for c in commands), espnow.MAX_COMMAND_CHARS)
        for command, (positions, _) in zip(commands, robot.moves):
            sent = [float(v) for v in command.split(',')[:8]]
            for got, want, turns in zip(sent, positions, link.turn_offsets):
                self.assertAlmostEqual(got, want + 360 * turns, delta=0.006)

    def test_get_up_also_starts_from_standing_and_after_a_failure(self):
        clock = [0.0]
        robot = FakeRobot(list(RESTING))
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: clock[0])
        sequence.toggle()
        self.drive(sequence, robot, clock, 10.0)
        self.assertEqual(sequence.stage, 'standing')
        self.assertTrue(sequence.get_up(TABLE))
        self.assertFalse(sequence.get_up(TABLE))           # not while one is running
        self.assertFalse(sequence.toggle())
        self.drive(sequence, robot, clock, 0.2)
        robot.request_telemetry = lambda: None             # the robot goes silent mid-motion
        self.drive(sequence, robot, clock, TABLE.duration_s + 10.0)
        self.assertEqual(sequence.stage, 'failed')
        self.assertTrue(sequence.get_up(TABLE))

    def test_a_leg_folded_the_other_way_is_refused_before_torque(self):
        clock = [0.0]
        present = list(RESTING)
        q1, q2 = present[0:2]
        present[0] = q2 - (q1 - q2)                         # FL elbow mirrored about the humerus
        robot = FakeRobot(present)
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: clock[0])
        sequence.get_up(TABLE)
        self.drive(sequence, robot, clock, 2.0)
        self.assertEqual(sequence.stage, 'failed')
        self.assertIsNone(robot.armed)
        self.assertEqual(robot.moves, [])


class GuiTests(unittest.TestCase):
    gui = test_startup_gui.StartupGuiTests
    setUp, tearDown, run_gui = gui.setUp, gui.tearDown, gui.run_gui

    def test_f_reads_the_legs_arms_them_eases_and_plays_the_table(self):
        import pygame
        link = FakeLink(HANGING, SQURO_WALLS)
        marks = self.run_gui(link, {5: ('get_up', key(pygame.K_f))}, frames=900,
                             argv=('--legs', 'BIOMIMETIC'))
        after = link.calls[marks['get_up']:]
        kinds = [c[0] for c in after]
        # Read the legs, full output, armed where they are, then the moves.
        self.assertLess(kinds.index('telemetry'), kinds.index('cap'))
        self.assertLess(kinds.index('cap'), kinds.index('arm'))
        self.assertLess(kinds.index('arm'), kinds.index('move'))
        moves = [c for c in after if c[0] == 'move']
        self.assertEqual(moves[0][2], su.STEP_MS)                 # the ease
        played = [c[1] for c in moves if c[2] == 0]                # then the table, move time 0
        self.assertTrue(played, 'no table frame went out')
        self.assertEqual(played[0], TABLE.frames[0])
        self.assertTrue(all(p in TABLE.frames for p in played))


class SimRobot:
    """The full MuJoCo model (gait_sim.GaitSim) behind StandUp's robot interface."""

    def __init__(self, sim):
        self.sim, self.replies, self.caps = sim, [], []

    def angles(self):
        q = self.sim.data.qpos
        return [rig['cad'][k] + rig['sign'] * math.degrees(q[rig['a' if k == 0 else 'b']])
                for rig in self.sim.rig.legs for k in (0, 1)]

    def request_telemetry(self):
        servos = {11 + i: {'responding': True, 'deg': a} for i, a in enumerate(self.angles())}
        self.replies.append({'kind': 'telemetry', 'servos': servos})

    def set_output_cap(self, pwm):
        self.caps.append(pwm)
        self.replies.append({'kind': 'cap', 'pwm': pwm, 'confirmed': 0xFF})

    def set_turn_offsets(self, present, model):
        pass

    def arm(self, positions):
        return self.sim.move_all(positions, 0)

    def move_all(self, positions, duration, record):
        return self.sim.move_all(positions, duration)


@unittest.skipUnless(rv.available(), 'mujoco or the model files are not installed')
class FullModelTests(unittest.TestCase):
    def get_up_from(self, roll):
        """Drop the model lying at ``roll`` (rad), let it settle, press F; (stage, upright, base height mm)."""
        import mujoco
        from gait_sim import GaitSim
        sim = GaitSim(BIOMIMETIC)
        sim.data.qpos[2] += 0.02
        mujoco.mju_euler2Quat(sim.data.qpos[3:7], [roll, 0.0, 0.0], 'XYZ')
        mujoco.mj_forward(sim.model, sim.data)
        sim.run_until(0.5)
        robot = SimRobot(sim)
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: sim.data.time)
        self.assertTrue(sequence.get_up(TABLE))
        end = sim.data.time + TABLE.duration_s + 8.0
        while sim.data.time < end and sequence.stage != 'standing':
            while robot.replies:
                sequence.feed(robot.replies.pop(0))
            sequence.update()
            sim.run_until(sim.data.time + 0.005)
        sim.run_until(sim.data.time + 1.0)                 # and it keeps standing
        base = sim.data.xmat[sim.base].reshape(3, 3)
        return sequence.stage, base[2, 2] > 0.9, sim.data.xpos[sim.base][2] * 1000.0

    def test_gets_up_from_its_back_and_either_side(self):
        # GaitSim does not round to servo ticks and its CAD angles differ from the
        # firmware's by up to 0.07 deg, so this is not the search's own model run.
        for name, roll in (('back', math.pi), ('right side', math.pi / 2), ('left side', -math.pi / 2)):
            for tilt in (-0.3, 0.0, 0.3):
                with self.subTest(name, tilt=tilt):
                    stage, upright, height = self.get_up_from(roll + tilt)
                    self.assertEqual(stage, 'standing')
                    self.assertTrue(upright, f'from its {name}: not upright, base at {height:.0f} mm')
                    self.assertGreater(height, 50.0)


if __name__ == '__main__':
    unittest.main()
