"""Jumps (J at P gain 400, K at 800): the tables, the gain handshake in StandUp, the link, the GUI keys, the full MuJoCo model."""
import os
os.environ.setdefault('SDL_VIDEODRIVER', 'dummy')
os.environ.setdefault('SDL_AUDIODRIVER', 'dummy')
import json
import math
import sys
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
from test_stand_up import RESTING, FakeRobot
from test_recovery import SimRobot
import test_startup_gui      # as a module: a TestCase imported by name would run here again
from test_startup_gui import FakeLink, key
from test_leg_detection import HANGING, SQURO_WALLS

JUMP = rc.RecoveryTable(BIOMIMETIC, rc.JUMP_FILE)
HIGH = rc.RecoveryTable(BIOMIMETIC, rc.HIGH_JUMP_FILE, p_gains=(rc.HIGH_JUMP_P_GAIN,))
STANDING = sg.standing_positions(BIOMIMETIC)


class GainRobot(FakeRobot):
    """FakeRobot that also answers the P gain command; ``confirm=None`` stays silent (old firmware)."""

    def __init__(self, angles, gain_confirm=0xFF):
        super().__init__(angles)
        self.gain_confirm, self.gains = gain_confirm, []

    def set_p_gain(self, gain):
        self.gains.append((gain, len(self.moves)))       # the gain, and how many moves went out before it
        if self.gain_confirm is not None:
            self.replies.append({'kind': 'gain', 'gain': gain, 'confirmed': self.gain_confirm})


class TableTests(unittest.TestCase):
    def test_both_tables_keep_the_leg_limits_start_in_the_stance_and_can_rise_from_their_end(self):
        for table, gain, name in ((JUMP, 400, rc.JUMP_FILE), (HIGH, 800, rc.HIGH_JUMP_FILE)):
            with self.subTest(gain=gain):
                self.assertIsNone(rc.unsafe_reason(BIOMIMETIC, table.frames))
                self.assertEqual((table.p_gain, table.frame_ms, table.hold), (gain, 5.0, None))
                stance = json.loads((Path(sg.GAIT_DIR) / name).read_text())['stance']
                for got, want in zip(table.frames[0], stance):
                    self.assertAlmostEqual(got, want, delta=0.01)
                _, error = su.plan_motion(BIOMIMETIC, table.frames[-1], sg.STAND_DEPTH,
                                          (sg.STAND_REACH_FRONT, sg.STAND_REACH_HIND))
                self.assertIsNone(error)
        # Each landed in at least 95 % of the full-model grid it was checked on.
        for name in (rc.JUMP_FILE, rc.HIGH_JUMP_FILE):
            meta = json.loads((Path(sg.GAIT_DIR) / name).read_text())
            self.assertGreaterEqual(meta['full_model']['grid']['landed'], 0.95, name)

    def test_the_high_jump_loads_only_where_p_gain_800_is_allowed(self):
        with self.assertRaisesRegex(ValueError, 'P gain 800'):
            rc.RecoveryTable(BIOMIMETIC, rc.HIGH_JUMP_FILE)
        with self.assertRaisesRegex(ValueError, 'P gain 400'):
            rc.RecoveryTable(BIOMIMETIC, rc.JUMP_FILE, p_gains=(800,))


class LinkTests(unittest.TestCase):
    def test_gain_command_and_reply(self):
        link = espnow.q8_espnow.__new__(espnow.q8_espnow)
        sent = []
        link.serialHandler = type('Port', (), {'write': lambda self, data: sent.append(data)})()
        link.torque_on = True
        link.set_p_gain(800)
        self.assertEqual(sent, [b'800,0,0,0,0,0,0,0,12,0,1;'])
        self.assertEqual(espnow.decode_reply([espnow.TAG_GAIN, 800, 0xFF] + [0] * 97),
                         {'kind': 'gain', 'gain': 800, 'confirmed': 0xFF})

    def test_boot_reply(self):
        self.assertEqual(espnow.decode_reply([espnow.TAG_BOOT, 9, 0x2345, 0x1] + [0] * 96),
                         {'kind': 'boot', 'reason': 9, 'reason_text': 'brownout', 'uptime_ms': 0x12345})
        self.assertEqual(espnow.decode_reply([espnow.TAG_BOOT, 4, 0, 0] + [0] * 96)['reason_text'], 'crash')


def _drive(sequence, robot, clock, seconds, dt=0.005):
    for _ in range(round(seconds / dt)):
        while robot.replies:
            sequence.feed(robot.replies.pop(0))
        sequence.update()
        clock[0] += dt


def _standing(robot):
    clock = [0.0]
    sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: clock[0])
    sequence.toggle()
    _drive(sequence, robot, clock, 10.0)
    assert sequence.stage == 'standing', sequence.error
    return sequence, clock


class SequenceTests(unittest.TestCase):
    def test_j_plays_the_whole_table_at_the_default_gain_and_stands_again(self):
        robot = GainRobot(list(RESTING))
        sequence, clock = _standing(robot)
        start = len(robot.moves)
        self.assertTrue(sequence.jump(JUMP))
        _drive(sequence, robot, clock, JUMP.duration_s + 6.0)
        self.assertEqual(sequence.stage, 'standing', sequence.error)
        self.assertEqual([p for p, ms in robot.moves[start:] if ms == 0], JUMP.frames)
        self.assertEqual(robot.gains, [])
        for got, want in zip(robot.moves[-1][0], STANDING):
            self.assertAlmostEqual(got, want, delta=0.05)

    def test_k_sets_800_before_anything_moves_and_400_before_the_rise(self):
        robot = GainRobot(list(RESTING))
        sequence, clock = _standing(robot)
        start = len(robot.moves)
        self.assertTrue(sequence.jump(HIGH))
        self.assertEqual(sequence.stage, 'gaining')
        _drive(sequence, robot, clock, HIGH.duration_s + 6.0)
        self.assertEqual(sequence.stage, 'standing', sequence.error)
        frames = [i for i, (p, ms) in enumerate(robot.moves) if i >= start and ms == 0]
        self.assertEqual([robot.moves[i][0] for i in frames], HIGH.frames)
        (high, before_high), (low, before_low) = robot.gains
        self.assertEqual((high, before_high), (800, start))               # before the ease to the first frame
        self.assertEqual((low, before_low), (400, frames[-1] + 1))        # right after the last frame
        self.assertLess(before_low, len(robot.moves))                     # the rise came after it

    def test_k_without_a_gain_reply_never_plays_and_asks_for_400(self):
        robot = GainRobot(list(RESTING), gain_confirm=None)              # firmware without command 12
        sequence, clock = _standing(robot)
        start = len(robot.moves)
        self.assertTrue(sequence.jump(HIGH))
        _drive(sequence, robot, clock, 3.0)
        self.assertEqual(sequence.stage, 'failed')
        self.assertIn('P gain 800', sequence.error)
        self.assertIn('firmware', sequence.diagnosis.text())
        self.assertEqual(robot.moves[start:], [])
        self.assertEqual([g for g, _ in robot.gains], [800, 400])

    def test_k_stops_when_a_servo_does_not_confirm_the_gain(self):
        robot = GainRobot(list(RESTING), gain_confirm=0xFF & ~(1 << 3))   # ID 14
        sequence, clock = _standing(robot)
        start = len(robot.moves)
        self.assertTrue(sequence.jump(HIGH))
        _drive(sequence, robot, clock, 3.0)
        self.assertEqual(sequence.stage, 'failed')
        self.assertIn('servo ID 14', sequence.error)
        self.assertEqual(robot.moves[start:], [])
        self.assertEqual([g for g, _ in robot.gains], [800, 400])

    def test_a_board_restart_mid_jump_stops_it_with_a_power_diagnosis(self):
        # On the robot the push of K made the board restart (power-on, then brownout).
        robot = GainRobot(list(RESTING))
        sequence, clock = _standing(robot)
        self.assertTrue(sequence.jump(HIGH))
        _drive(sequence, robot, clock, 1.5)
        self.assertEqual(sequence.stage, 'recovering')
        robot.replies.append(espnow.decode_reply([espnow.TAG_BOOT, 1, 40, 0]))
        _drive(sequence, robot, clock, 0.01)
        self.assertEqual(sequence.stage, 'failed')
        self.assertIn('restarted (power-on)', sequence.error)
        self.assertEqual(sequence.diagnosis.category, 'power')
        self.assertIn('lost power and restarted (power-on) while jumping', sequence.diagnosis.text())
        self.assertIn('J and K draw far more', sequence.diagnosis.text())
        sent = len(robot.moves)
        _drive(sequence, robot, clock, 1.0)
        self.assertEqual(len(robot.moves), sent, 'frames went on after the restart')
        self.assertEqual(robot.gains[-1][0], 400)

    def test_a_restart_soon_after_a_lost_gain_reply_becomes_the_diagnosis(self):
        class Rebooting(GainRobot):
            """Confirms 800; the board is restarting when 400 is asked for."""
            def set_p_gain(self, gain):
                self.gain_confirm = 0xFF if gain == 800 else None
                super().set_p_gain(gain)

        robot = Rebooting(list(RESTING))
        sequence, clock = _standing(robot)
        self.assertTrue(sequence.jump(HIGH))
        _drive(sequence, robot, clock, HIGH.duration_s + 3.0)
        self.assertEqual(sequence.stage, 'failed')
        self.assertIn('P gain 400', sequence.error)
        self.assertIn('answered it earlier', sequence.diagnosis.text())   # 800 came back, so it has command 12
        self.assertNotIn('flash', sequence.diagnosis.text())
        robot.replies.append(espnow.decode_reply([espnow.TAG_BOOT, 9, 900, 0]))
        _drive(sequence, robot, clock, 0.01)
        self.assertEqual(sequence.diagnosis.category, 'power')
        self.assertIn('(brownout) while jumping', sequence.diagnosis.text())
        # Long after a failure a restart is something else (the battery switched off and on).
        _drive(sequence, robot, clock, su.RESTART_WINDOW_S + 1.0)
        diagnosis = sequence.diagnosis
        robot.replies.append(espnow.decode_reply([espnow.TAG_BOOT, 1, 50, 0]))
        _drive(sequence, robot, clock, 0.01)
        self.assertIs(sequence.diagnosis, diagnosis)

    def test_a_restart_with_the_legs_released_is_not_a_failure(self):
        robot = GainRobot(list(RESTING))
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: 0.0)
        self.assertIsNone(sequence.feed(espnow.decode_reply([espnow.TAG_BOOT, 1, 30, 0])))
        self.assertEqual((sequence.stage, sequence.reports()), ('released', []))

    def test_jumps_only_from_standing(self):
        robot = GainRobot(list(RESTING))
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: 0.0)
        self.assertFalse(sequence.jump(JUMP))
        sequence.stage = 'reared'
        self.assertFalse(sequence.jump(HIGH))
        self.assertEqual((robot.moves, robot.gains), ([], []))


class GainLink(FakeLink):
    def set_p_gain(self, gain):
        self.calls.append(('gain', gain))
        values = [0] * 100
        values[0], values[1], values[2] = espnow.TAG_GAIN, gain, 0xFF
        self._reply(values)


class GuiTests(unittest.TestCase):
    gui = test_startup_gui.StartupGuiTests
    setUp, tearDown, run_gui = gui.setUp, gui.tearDown, gui.run_gui

    def _press(self, pygame_key):
        init = su.StandUp.__init__

        def standing(self, *args, **kwargs):     # skip the stand-up itself (tested above)
            init(self, *args, **kwargs)
            self.stage, self._commanded, self._armed = 'standing', list(STANDING), True

        link = GainLink(HANGING, SQURO_WALLS)
        with patch.object(su.StandUp, '__init__', standing):
            marks = self.run_gui(link, {5: ('jump', key(pygame_key))}, frames=900, argv=('--legs', 'BIOMIMETIC'))
        calls = link.calls[marks['jump']:]
        return [c[1] for c in calls if c[0] == 'move' and c[2] == 0], [c[1] for c in calls if c[0] == 'gain']

    def test_j_plays_the_jump(self):
        import pygame
        played, gains = self._press(pygame.K_j)
        self.assertTrue(played, 'no table frame went out')
        self.assertEqual(played[0], JUMP.frames[0])
        self.assertTrue(all(p in JUMP.frames for p in played))
        self.assertEqual(gains, [])

    def test_k_plays_the_high_jump_at_p_gain_800(self):
        import pygame
        played, gains = self._press(pygame.K_k)
        self.assertTrue(played, 'no table frame went out')
        self.assertEqual(played[0], HIGH.frames[0])
        self.assertTrue(all(p in HIGH.frames for p in played))
        self.assertEqual(gains[0], 800)


@unittest.skipUnless(rv.available(), 'mujoco or the model files are not installed')
class FullModelTests(unittest.TestCase):
    def test_both_jumps_fly_land_on_the_feet_and_stand_again(self):
        import mujoco
        from gait_sim import GaitSim

        class Robot(SimRobot):
            """The model's leg servos take the P gain the GUI asks for."""
            gain = sg.TABLE_P_GAIN

            def set_p_gain(self, gain):
                for a in self.sim.actuators:
                    self.sim.model.actuator_gainprm[a, 0] *= gain / self.gain
                    self.sim.model.actuator_biasprm[a, 1] *= gain / self.gain
                self.gain = gain
                self.replies.append({'kind': 'gain', 'gain': gain, 'confirmed': 0xFF})

        # (table, servo stiffness, least air time in ms): about 125 and 220 ms at x1.
        for table, kp, least_air in ((JUMP, 1.0, 90), (HIGH, 1.0, 180), (JUMP, 0.8, 80), (HIGH, 0.8, 160)):
            with self.subTest(p_gain=table.p_gain, kp=kp):
                sim = GaitSim(BIOMIMETIC, kp_scale=kp)
                m, d = sim.model, sim.data
                floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'floor')
                sim.run_until(0.5)
                robot = Robot(sim)
                sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: d.time)
                air, tilt, touched = 0.0, 0.0, set()

                def until(stage, seconds):
                    nonlocal air, tilt
                    end = d.time + seconds
                    while d.time < end and sequence.stage != stage:
                        while robot.replies:
                            sequence.feed(robot.replies.pop(0))
                        sequence.update()
                        for _ in range(5):                               # 5 ms, one model step at a time
                            sim.run_until(d.time + m.opt.timestep)
                            contacts = [c.geom1 if c.geom2 == floor else c.geom2 for c in d.contact[:d.ncon]
                                        if floor in (c.geom1, c.geom2)]
                            air += m.opt.timestep * (not contacts)
                            touched.update(g for g in contacts if m.geom_priority[g] != 1
                                           and 'tail' not in (m.geom(g).name or ''))
                        tilt = max(tilt, math.degrees(math.acos(min(1.0, d.xmat[sim.base][8]))))
                    self.assertEqual(sequence.stage, stage, sequence.error)

                sequence.toggle()                                        # T
                until('standing', 10.0)
                air, tilt = 0.0, 0.0
                self.assertTrue(sequence.jump(table))                    # J or K
                until('standing', table.duration_s + 8.0)
                sim.run_until(d.time + 1.0)
                self.assertGreater(1000 * air, least_air)
                self.assertLess(tilt, 10.0)
                self.assertEqual(touched, set(), 'something but the feet and tail touched the floor')
                self.assertEqual(robot.gain, sg.TABLE_P_GAIN)
                self.assertGreater(d.xmat[sim.base][8], 0.99)
                self.assertGreater(d.xpos[sim.base][2], 0.058)


if __name__ == '__main__':
    unittest.main()
