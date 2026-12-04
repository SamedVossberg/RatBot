"""Hardware-free checks for the SQuRo stand-up and lie-down."""
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'ratbot'))
import espnow
import squro_gait as sg
import stand_up as su
from leg_designs import BIOMIMETIC
from leg_detection import near_change_point


def pose_at(depth):
    """All four feet at their stance x with the floor ``depth`` below the axes."""
    positions = []
    for solver in BIOMIMETIC.leg_solvers():
        q1, q2, ok = solver.ik_solve(solver.spec.stance[0], depth - solver.contact_radius)
        assert ok
        positions += [float(q1), float(q2)]
    return positions


RESTING = pose_at(29.0)   # feet and front elbows on the floor, unpowered
STANDING = sg.standing_positions(BIOMIMETIC)
BELLY = 26.1              # belly plate below the servo axes (mm)


def moves(phases):
    """Every waypoint of a plan, in order."""
    return [w for kind, _, value, _ in phases if kind != 'hold' for w in value]


def gap(positions):
    solvers = BIOMIMETIC.leg_solvers()
    pivots = [s.pivots(*positions[i * 2: i * 2 + 2]) for i, s in enumerate(solvers)]
    return min(sg.leg_gap(pivots[f], pivots[h], solvers[f].contact_radius) for f, h in ((0, 2), (1, 3)))


class PlanTests(unittest.TestCase):
    def test_rise_from_rest_ends_in_the_standing_pose(self):
        phases, error = su.plan_rise(BIOMIMETIC, RESTING)
        self.assertIsNone(error)
        self.assertEqual([(kind, name) for kind, name, _, _ in phases],
                         [('move', 'tucking'), ('move', 'pushing up'), ('hold', 'holding'),
                          ('move', 'stepping'), ('hold', 'holding'),
                          ('move', 'stepping'), ('hold', 'holding')])
        # The pose the trot starts from and returns to, held at the end.
        for got, want in zip(phases[-1][2], STANDING):
            self.assertAlmostEqual(got, want, delta=0.05)

    def test_lying_down_ends_on_the_belly_with_the_feet_clear(self):
        phases, error = su.plan_lower(BIOMIMETIC, STANDING)
        self.assertIsNone(error)
        last = moves(phases)[-1]
        self.assertEqual(phases[-1][0], 'lower')
        for got, want in zip(last, su.lying_positions(BIOMIMETIC)):
            self.assertAlmostEqual(got, want, delta=0.05)
        self.assertLess(su.TUCK_DEPTH, BELLY)                     # the belly carries the body
        for leg, solver in enumerate(BIOMIMETIC.leg_solvers()):
            q1, q2 = last[leg * 2: leg * 2 + 2]
            self.assertAlmostEqual(solver.contact_depth(q1, q2), su.TUCK_DEPTH, delta=0.05)
            self.assertLess(solver.pivots(q1, q2)['E'][1], BELLY - 2.0)   # elbows/knees too

    def test_no_foot_slides_while_it_carries_the_body(self):
        # Pushing up and lowering move the feet straight up and down; a step
        # moves only the feet it lifts. Only the tuck, with the body on its
        # belly, moves feet sideways on the floor.
        solvers = BIOMIMETIC.leg_solvers()
        for phases, _ in (su.plan_rise(BIOMIMETIC, RESTING), su.plan_lower(BIOMIMETIC, STANDING)):
            previous = None
            for kind, name, value, lifted in phases:
                if kind == 'hold':
                    continue
                for positions in value:
                    feet = [s.pivots(*positions[i * 2: i * 2 + 2])['F'] for i, s in enumerate(solvers)]
                    if previous is not None and name != 'tucking':
                        for leg in range(4):
                            if leg not in lifted:
                                self.assertAlmostEqual(feet[leg][0], previous[leg][0], delta=0.01,
                                                       msg=f'{name}: {su.LEGS[leg]}')
                    previous = feet

    def test_the_steps_keep_the_trot_margins(self):
        for phases, _ in (su.plan_rise(BIOMIMETIC, RESTING), su.plan_lower(BIOMIMETIC, STANDING)):
            steps = [w for kind, name, value, _ in phases if name == 'stepping' for w in value]
            self.assertEqual(len(steps), 2 * su.STEP_FRAMES)
            margins = sg.margins(BIOMIMETIC, steps, su.STEP_MS, su.STAND_DEPTH)
            self.assertGreaterEqual(margins['gap'], sg.MIN_LEG_GAP)
            self.assertGreaterEqual(margins['change'], sg.CHANGE_POINT_MARGIN)
            self.assertGreaterEqual(margins['fold'], sg.MIN_FOLD)
            self.assertGreaterEqual(margins['clearance'], sg.MIN_CLEARANCE)

    def test_rise_keeps_front_and_hind_legs_as_far_apart_as_resting(self):
        phases, _ = su.plan_rise(BIOMIMETIC, RESTING)
        self.assertGreaterEqual(min(gap(w) for w in moves(phases)), gap(RESTING) - 0.1)
        self.assertGreater(gap(moves(phases)[-1]), sg.MIN_LEG_GAP)

    def test_every_waypoint_is_safe(self):
        for start, plan in ((RESTING, su.plan_rise), (BIOMIMETIC.mount_positions(), su.plan_rise),
                            (su.lying_positions(BIOMIMETIC), su.plan_rise), (STANDING, su.plan_lower)):
            phases, error = plan(BIOMIMETIC, start)
            self.assertIsNone(error)
            previous = start
            for positions in moves(phases):
                for leg, solver in enumerate(BIOMIMETIC.leg_solvers()):
                    q1, q2 = positions[leg * 2: leg * 2 + 2]
                    self.assertFalse(near_change_point(solver, q1, q2))
                    self.assertLessEqual(abs(q1 - previous[leg * 2]), su.MAX_STEP_DEG)
                    self.assertLessEqual(abs(q2 - previous[leg * 2 + 1]), su.MAX_STEP_DEG)
                previous = positions

    def test_a_leg_folded_the_other_way_is_refused(self):
        solver = BIOMIMETIC.solver()
        q1, q2 = RESTING[0:2]
        foot = solver.pivots(q1, q2)['F']
        # Same foot position on the other elbow branch.
        other = solver.__class__(solver.spec)
        other.branch = -solver.branch
        b1, b2, ok = other.ik_solve(*foot)
        self.assertTrue(ok)
        start = list(RESTING)
        start[0:2] = [float(b1), float(b2)]
        phases, error = su.plan_rise(BIOMIMETIC, start)
        self.assertIsNone(phases)
        self.assertIn('FL is folded the other way', error)

    def test_wrapped_readings_are_brought_back_to_the_model(self):
        present = list(RESTING)
        present[5] += 360.0                                   # ID16 read past its edge
        self.assertAlmostEqual(su.model_angles(BIOMIMETIC, present)[5], RESTING[5])


class FakeRobot:
    def __init__(self, angles, confirm=0xFF):
        self.angles, self.confirm = angles, confirm
        self.replies, self.moves, self.caps, self.armed = [], [], [], None
        self.offsets_from = None

    def request_telemetry(self):
        servos = {11 + i: {'responding': True, 'deg': a} for i, a in enumerate(self.angles)}
        self.replies.append({'kind': 'telemetry', 'servos': servos})

    def set_output_cap(self, pwm):
        self.caps.append(pwm)
        self.replies.append({'kind': 'cap', 'pwm': pwm, 'confirmed': self.confirm})

    def set_turn_offsets(self, present, model):
        self.offsets_from = (present, model)

    def arm(self, positions):
        self.armed = list(positions)
        self.angles = list(positions)
        return True

    def move_all(self, positions, duration, record):
        self.moves.append((list(positions), duration))
        self.angles = list(positions)          # the servos follow
        return True


class SequenceTests(unittest.TestCase):
    def drive(self, sequence, robot, clock, frames=200):
        for _ in range(frames):
            while robot.replies:
                sequence.feed(robot.replies.pop(0))
            sequence.update()
            clock[0] += 0.05

    def test_stand_up_then_lie_down(self):
        clock = [0.0]
        present = list(RESTING)
        present[5] += 360.0
        robot = FakeRobot(present)
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: clock[0])
        self.assertFalse(sequence.blocks_movement())
        self.assertTrue(sequence.toggle())
        self.drive(sequence, robot, clock)
        self.assertEqual(sequence.stage, 'standing', sequence.error)
        self.assertTrue(sequence.active)
        # Full output confirmed before torque came on, and kept.
        self.assertEqual(robot.caps, [su.FULL_PWM])
        # Armed on the measured pose, so nothing jumped at torque-on.
        for got, want in zip(robot.armed, RESTING):
            self.assertAlmostEqual(got, want, delta=1e-6)
        self.assertEqual(robot.offsets_from[0], present)
        # The servos followed, so every hold settled at its first read-back.
        self.assertEqual([m for m, _ in robot.moves], moves(su.plan_rise(BIOMIMETIC, RESTING)[0]))
        self.assertTrue(all(duration == su.STEP_MS for _, duration in robot.moves))

        robot.moves.clear()
        self.assertTrue(sequence.toggle())
        self.drive(sequence, robot, clock)
        self.assertEqual(sequence.stage, 'crouched', sequence.error)
        self.assertFalse(sequence.active)
        self.assertEqual(robot.caps, [su.FULL_PWM, su.FULL_PWM])     # never below full
        self.assertEqual([m for m, _ in robot.moves], moves(su.plan_lower(BIOMIMETIC, STANDING)[0]))
        self.assertIn('LYING DOWN', sequence.label())

    def test_a_sagging_joint_is_held_on_its_target(self):
        # FL's elbow sags 15 deg whenever its foot carries the body (below the
        # belly plate): past the 12 deg read-back tolerance without the holds.
        clock = [0.0]
        solver = BIOMIMETIC.solver()

        class Sagging(FakeRobot):
            def move_all(self, positions, duration, record):
                super().move_all(positions, duration, record)
                if solver.contact_depth(*positions[0:2]) > BELLY:
                    self.angles[0] -= 15.0
                return True

        robot = Sagging(list(RESTING))
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: clock[0])
        sequence.toggle()
        self.drive(sequence, robot, clock, frames=400)
        self.assertEqual(sequence.stage, 'standing', sequence.error)
        self.assertLess(abs(robot.angles[0] - STANDING[0]), su.HOLD_TOLERANCE)
        self.assertGreater(robot.moves[-1][0][0], STANDING[0] + 10.0)   # the goal leads the sag
        for got, want in zip(robot.moves[-1][0][2:], STANDING[2:]):
            self.assertAlmostEqual(got, want, delta=1e-6)            # the rest need nothing

        # The first step lifts FL (with BR): it lifts without its correction.
        rise = moves(su.plan_rise(BIOMIMETIC, RESTING)[0])
        step_a = rise[4 + su.PUSH_STEPS]
        first = next(m for m, _ in robot.moves if m[6:8] == step_a[6:8])
        self.assertEqual(first[0:2], step_a[0:2])

        # Lying down, the correction fades out: the last goal is the lying pose.
        robot.moves.clear()
        sequence.toggle()
        self.drive(sequence, robot, clock, frames=400)
        self.assertEqual(sequence.stage, 'crouched', sequence.error)
        for got, want in zip(robot.moves[-1][0], su.lying_positions(BIOMIMETIC)):
            self.assertAlmostEqual(got, want, delta=1e-6)

    def test_a_wedged_joint_is_not_pushed_harder(self):
        # FR's elbow sits 5 deg short at 500 mA: the legs are pressed against
        # each other, and pushing it harder would only press them harder.
        clock = [0.0]

        class Wedged(FakeRobot):
            def request_telemetry(self):
                super().request_telemetry()
                if self.armed is not None:
                    self.replies[-1]['servos'][13].update(deg=self.angles[2] - 5.0, current=500)

        robot = Wedged(list(RESTING))
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: clock[0])
        sequence.toggle()
        self.drive(sequence, robot, clock)
        self.assertEqual(sequence.stage, 'standing', sequence.error)
        # No correction was ever added, and no hold waited out its tries.
        self.assertEqual([m for m, _ in robot.moves], moves(su.plan_rise(BIOMIMETIC, RESTING)[0]))

    def test_unconfirmed_cap_stops_before_torque(self):
        clock = [0.0]
        robot = FakeRobot(list(RESTING), confirm=0x7F)
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: clock[0])
        sequence.toggle()
        self.drive(sequence, robot, clock)
        self.assertEqual(sequence.stage, 'failed')
        self.assertIn('servo ID 18 did not confirm', sequence.error)   # bit 7 missing
        self.assertIsNone(robot.armed)
        self.assertEqual(robot.moves, [])

    def test_a_silent_servo_is_named_and_reported(self):
        clock = [0.0]

        class OneSilent(FakeRobot):
            def request_telemetry(self):
                super().request_telemetry()
                self.replies[-1]['servos'][16]['responding'] = False

        robot = OneSilent(list(RESTING))
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: clock[0])
        sequence.toggle()
        failure = sequence.feed(robot.replies.pop(0))
        self.assertEqual(failure, 'no answer from BL shoulder (ID 16)')
        self.assertEqual(sequence.stage, 'failed')
        self.assertEqual(sequence.diagnosis.category, 'communication')
        self.assertEqual(sequence.diagnosis.servos, (16,))
        self.assertIsNone(robot.armed)
        reports = sequence.reports()
        self.assertEqual(reports[0], 'Stand-up stopped: no answer from BL shoulder (ID 16).')
        self.assertTrue(reports[1].startswith('Communication problem'))
        self.assertEqual(sequence.reports(), [])                      # each line once

    def test_a_joint_left_short_of_the_stance_is_a_torque_problem(self):
        clock = [0.0]

        class Weak(FakeRobot):
            def move_all(self, positions, duration, record):
                kept = self.angles[3]                                # FR shoulder cannot lift
                sent = super().move_all(positions, duration, record)
                self.angles[3] = kept
                return sent

        robot = Weak(list(RESTING))
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: clock[0])
        sequence.toggle()
        self.drive(sequence, robot, clock, frames=600)               # every hold tries its all
        self.assertEqual(sequence.stage, 'failed')
        self.assertFalse(sequence.active)                            # no trot from here
        self.assertIn('did not reach its standing pose', sequence.error)
        self.assertEqual(sequence.diagnosis.category, 'torque')
        self.assertIn('FR shoulder (ID 14)', sequence.diagnosis.detail)

    def test_a_latched_overload_is_named_before_torque_comes_on(self):
        clock = [0.0]

        class Overloaded(FakeRobot):
            def request_telemetry(self):
                super().request_telemetry()
                self.replies[-1]['servos'][17].update(fault=True, error=32)

        robot = Overloaded(list(RESTING))
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: clock[0])
        sequence.toggle()
        self.drive(sequence, robot, clock)
        self.assertEqual(sequence.stage, 'failed')
        self.assertIsNone(robot.armed)
        self.assertEqual(sequence.diagnosis.category, 'torque')
        self.assertIn('BR elbow (ID 17) reports overload', sequence.diagnosis.detail)
        self.assertIn('battery off and on', sequence.diagnosis.action)

    def test_an_unconfirmed_cap_is_diagnosed_from_a_read_back(self):
        clock = [0.0]
        robot = FakeRobot(list(RESTING), confirm=0xFF & ~(1 << 2))
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: clock[0])
        sequence.toggle()
        self.drive(sequence, robot, clock)
        self.assertIn('servo ID 13 did not confirm', sequence.error)
        # Every servo answered the read-back: an intermittent link.
        self.assertEqual(sequence.diagnosis.category, 'communication')
        self.assertIn('now and then', sequence.diagnosis.action)
        self.assertIn('T: Retry', sequence.label())

    def test_an_unplannable_start_is_a_pose_problem(self):
        clock = [0.0]
        solver = BIOMIMETIC.solver()
        foot = solver.pivots(*RESTING[0:2])['F']
        other = solver.__class__(solver.spec)
        other.branch = -solver.branch
        b1, b2, _ = other.ik_solve(*foot)
        start = list(RESTING)
        start[0:2] = [float(b1), float(b2)]
        robot = FakeRobot(start)
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: clock[0])
        sequence.toggle()
        self.drive(sequence, robot, clock)
        self.assertEqual(sequence.diagnosis.category, 'pose')
        self.assertIn('FL is folded the other way', sequence.diagnosis.detail)

    def test_silence_fails_cleanly(self):
        clock = [0.0]

        class Silent(FakeRobot):
            def request_telemetry(self):
                pass

        robot = Silent(list(RESTING))
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: clock[0])
        sequence.toggle()
        self.drive(sequence, robot, clock)
        self.assertEqual(sequence.stage, 'failed')
        self.assertIn('no reply', sequence.error)
        self.assertIsNone(robot.armed)

    def test_hold_after_calibration_restores_full_output(self):
        clock = [0.0]
        robot = FakeRobot(BIOMIMETIC.mount_positions())
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: clock[0])
        sequence.hold(BIOMIMETIC.mount_positions())
        # A full-output mounting pose is still short of the walking stance.
        self.assertNotEqual(sequence.stage, 'standing')
        self.assertEqual(robot.caps, [su.FULL_PWM])
        self.drive(sequence, robot, clock)
        self.assertEqual(sequence.stage, 'mounted', sequence.error)
        self.assertTrue(sequence.active)
        self.assertEqual(robot.moves, [])           # holds the pose, nothing moves
        self.assertTrue(sequence.toggle())
        self.drive(sequence, robot, clock)
        self.assertEqual(sequence.stage, 'standing', sequence.error)
        self.assertEqual([m for m, _ in robot.moves],
                         moves(su.plan_rise(BIOMIMETIC, BIOMIMETIC.mount_positions())[0]))

    def test_hold_refuses_to_stand_on_an_unconfirmed_cap(self):
        clock = [0.0]
        robot = FakeRobot(list(RESTING), confirm=0x7F)
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: clock[0])
        sequence.hold(BIOMIMETIC.mount_positions())
        self.drive(sequence, robot, clock)
        self.assertEqual(sequence.stage, 'failed')
        self.assertIn('output cap', sequence.error)

    def test_hold_fails_cleanly_without_a_reply(self):
        clock = [0.0]

        class Silent(FakeRobot):
            def set_output_cap(self, pwm):
                self.caps.append(pwm)

        robot = Silent(list(RESTING))
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: clock[0])
        sequence.hold(BIOMIMETIC.mount_positions())
        self.drive(sequence, robot, clock)
        self.assertEqual(sequence.stage, 'failed')
        self.assertIn('no reply', sequence.error)


class ArmTests(unittest.TestCase):
    def test_arming_while_holding_never_drops_torque(self):
        with patch('serial.Serial') as port:
            port.return_value.write.side_effect = len
            link = espnow.q8_espnow('mock')
            link.arm([0.0] * 8)
            port.return_value.write.reset_mock()
            link.arm([1.0] * 8)
            sent = [c[0][0].decode() for c in port.return_value.write.call_args_list]
            self.assertEqual(len(sent), 1)
            self.assertTrue(sent[0].endswith(',1;'))


if __name__ == '__main__':
    unittest.main()
