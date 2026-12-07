"""Head yaw control and the biomimetic test trot, without hardware."""
import os
os.environ.setdefault('SDL_VIDEODRIVER', 'dummy')
os.environ.setdefault('SDL_AUDIODRIVER', 'dummy')
import json
import math
import runpy
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'ratbot'))
sys.path.insert(0, str(ROOT))
import pygame
import head_control as hc
import squro_gait as sg
from input_handler import InputHandler
from leg_designs import BIOMIMETIC
from leg_detection import near_change_point
from test_leg_detection import HANGING, SQURO_WALLS
from test_startup_gui import FakeLink, key
from test_stand_up import RESTING


def peak_lift(profile):
    """The lift at the highest swing frame: an odd frame count straddles the sine's peak."""
    return profile.lift * max(math.sin((i + 1) * math.pi / profile.swing) for i in range(profile.swing))


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


class Recorder:
    def __init__(self):
        self.heads = []

    def move_head(self, deg, ms):
        self.heads.append((deg, ms))


class Home(unittest.TestCase):
    def setUp(self):
        self.home = tempfile.TemporaryDirectory()
        self.patch_home = patch.dict(os.environ, {'Q8BOT_HOME': self.home.name})
        self.patch_home.start()

    def tearDown(self):
        self.patch_home.stop()
        self.home.cleanup()


class HeadControlTests(Home):
    def test_unmeasured_limits_are_narrow_and_clamp(self):
        clock, robot = Clock(), Recorder()
        head = hc.HeadControl(robot, clock=clock)
        self.assertEqual(head.limits, hc.DEFAULT_LIMITS)
        self.assertFalse(head.measured)
        for _ in range(100):                   # 5 s of holding left
            clock.now += 0.05
            head.update(-1)
        self.assertEqual(head.angle, hc.DEFAULT_LIMITS[1])
        self.assertTrue(all(hc.DEFAULT_LIMITS[0] <= d <= hc.DEFAULT_LIMITS[1] for d, _ in robot.heads))
        self.assertIn('not measured', head.label())

    def test_commands_are_rate_limited_and_timed(self):
        clock, robot = Clock(), Recorder()
        head = hc.HeadControl(robot, clock=clock)
        for _ in range(200):                   # 1 s of frames at 200 Hz
            clock.now += 0.005
            head.update(+1)
        self.assertLessEqual(len(robot.heads), 21)
        self.assertTrue(all(ms == hc.MOVE_MS for _, ms in robot.heads))
        # Nothing is resent while the head is still.
        sent = len(robot.heads)
        for _ in range(50):
            clock.now += 0.05
            head.update(0)
        self.assertLessEqual(len(robot.heads), sent + 1)

    def test_measured_limits_centre_and_swap_persist(self):
        clock, robot = Clock(), Recorder()
        head = hc.HeadControl(robot, clock=clock)
        head.set_limits((-24.0, 33.0))
        head.swap_direction()
        again = hc.HeadControl(Recorder(), clock=clock)
        self.assertEqual(again.limits, (-24.0, 33.0))
        self.assertTrue(again.measured and again.reversed)
        again.set_present(80.0)
        self.assertEqual(again.angle, 33.0)          # a reading outside is pulled in
        clock.now += 1.0
        again.update(0, centre=True)
        self.assertEqual(again.angle, 0.0)

    def test_swapped_sense_turns_the_other_way(self):
        clock, robot = Clock(), Recorder()
        head = hc.HeadControl(robot, clock=clock)
        clock.now = 1.0
        head.update(-1)
        clock.now = 1.1
        head.update(-1)
        left = head.angle
        head.swap_direction()
        head.set_present(0.0)
        clock.now = 2.0
        head.update(-1)
        clock.now = 2.1
        head.update(-1)
        self.assertGreater(left, 0)
        self.assertLess(head.angle, 0)

    def test_nothing_is_sent_without_a_key(self):
        clock, robot = Clock(), Recorder()
        head = hc.HeadControl(robot, clock=clock)
        head.set_present(-1.3)
        head.set_limits((-5.0, 30.0))           # even one that moves the target inward
        head.set_present(-9.0)
        for _ in range(40):
            clock.now += 0.05
            head.update(0)
        self.assertEqual(robot.heads, [])
        head.update(0, centre=True)
        self.assertEqual(robot.heads, [(0.0, hc.MOVE_MS)])


class TrotTests(unittest.TestCase):
    def test_every_frame_of_every_gait_keeps_every_margin(self):
        solvers = BIOMIMETIC.leg_solvers()
        for profile in sg.PROFILES + (sg.REVERSE, sg.TURN):
            trajectories = sg.build_trot(BIOMIMETIC, profile)
            self.assertEqual(set(trajectories), set(sg.DIRECTIONS))
            for direction, frames in trajectories.items():
                self.assertEqual(len(frames), profile.swing + profile.stance)
                m = sg.margins(BIOMIMETIC, frames, profile.frame_ms, profile.depth)
                label = (profile.key, direction)
                self.assertGreaterEqual(m['gap'], sg.MIN_LEG_GAP, label)
                self.assertGreaterEqual(m['change'], sg.CHANGE_POINT_MARGIN, label)
                self.assertGreaterEqual(m['fold'], sg.MIN_FOLD, label)
                self.assertGreaterEqual(m['clearance'], sg.MIN_CLEARANCE, label)
                self.assertLessEqual(m['speed'], sg.MAX_JOINT_SPEED, label)
                # Independently of margins(): stricter than detection's 15 deg.
                for frame in frames:
                    for leg, solver in enumerate(solvers):
                        q1, q2 = frame[leg * 2: leg * 2 + 2]
                        self.assertFalse(near_change_point(solver, q1, q2), label)

    def test_the_fast_gait_is_much_longer_and_faster(self):
        self.assertGreaterEqual(sg.FAST.stride, 2 * sg.SLOW.stride)
        self.assertGreaterEqual(sg.FAST.speed, 5 * sg.SLOW.speed)
        self.assertLess(sg.FAST.cycle_s, sg.SLOW.cycle_s / 2)

    def test_both_gaits_walk_where_the_robot_stands(self):
        standing = sg.standing_positions(BIOMIMETIC)
        for profile in sg.PROFILES:
            self.assertEqual(profile.depth, sg.STAND_DEPTH)          # never lower than standing
            for leg, solver in enumerate(BIOMIMETIC.leg_solvers()):
                foot = solver.pivots(*standing[leg * 2: leg * 2 + 2])['F']
                centre = sg.walking_stance(solver, leg, profile)
                self.assertAlmostEqual(foot[0], centre[0], delta=0.05)   # no slide into the trot
                self.assertAlmostEqual(foot[1], centre[1], delta=0.05)

    def test_the_fast_gait_lifts_high_and_walks_tall(self):
        self.assertGreaterEqual(sg.FAST.lift, 20.0)
        self.assertGreaterEqual(sg.FAST.speed, 140.0)
        self.assertGreaterEqual(sg.FAST.depth, sg.STANCE_DEPTH)   # no lower than the CAD stance
        self.assertGreaterEqual(sg.MIN_CLEARANCE, 20.0)           # elbows never carry the robot
        front = BIOMIMETIC.solver()
        path = sg.foot_path(sg.walking_stance(front, 0, sg.FAST), +1, sg.FAST)
        # The highest foot point clears the ground by the full lift.
        lowest_ground = sg.FAST.depth - front.contact_radius
        self.assertAlmostEqual(lowest_ground - min(y for _, y in path), peak_lift(sg.FAST), delta=0.01)

    def test_unsafe_gaits_are_refused_with_a_reason(self):
        crowded = sg.GaitProfile('X', 'crowded', stride=56, lift=12, swing=12, stance=24,
                                 frame_ms=25, ease_ms=500, reach_front=0, reach_hind=0)
        with self.assertRaisesRegex(ValueError, 'front and hind legs come within'):
            sg.build_trot(BIOMIMETIC, crowded)
        overreach = sg.GaitProfile('Y', 'overreach', stride=38, lift=12, swing=12, stance=24,
                                   frame_ms=20, ease_ms=500, reach_front=34, reach_hind=14)
        with self.assertRaisesRegex(ValueError, 'change point|reach'):
            sg.build_trot(BIOMIMETIC, overreach)
        hasty = sg.GaitProfile('Z', 'hasty', stride=38, lift=20, swing=4, stance=8,
                               frame_ms=20, ease_ms=500, reach_front=16, reach_hind=14)
        with self.assertRaisesRegex(ValueError, 'deg/s'):
            sg.build_trot(BIOMIMETIC, hasty)

    def test_closest_front_and_hind_parts_have_room_even_standing(self):
        solvers = BIOMIMETIC.leg_solvers()
        for home in (sg.standing_positions(BIOMIMETIC), BIOMIMETIC.mount_positions()):
            pivots = [s.pivots(*home[i * 2: i * 2 + 2]) for i, s in enumerate(solvers)]
            self.assertGreater(sg.leg_gap(pivots[0], pivots[2], solvers[0].contact_radius), sg.MIN_LEG_GAP)
            m = sg.margins(BIOMIMETIC, [home], 1000, sg.STAND_DEPTH)
            self.assertGreaterEqual(m['change'], sg.CHANGE_POINT_MARGIN)
            self.assertGreaterEqual(m['fold'], sg.MIN_FOLD)

    def test_direction_changes_wait_for_the_feet_to_meet(self):
        for profile in sg.PROFILES + (sg.REVERSE, sg.TURN):
            trajectories = sg.build_trot(BIOMIMETIC, profile)
            n = len(trajectories['f'])
            for pair, frames in sg.direction_switches(trajectories).items():
                ordered = sorted(frames)
                waits = [(b - a) % n or n for a, b in zip(ordered, ordered[1:] + ordered[:1])]
                self.assertLessEqual(max(waits), n // 2, (profile.key, pair))   # at most half a cycle

    def test_turning_while_walking_never_jumps(self):
        clock = Clock()
        trot = sg.SquroTrot(BIOMIMETIC, clock=clock)
        for profile in sg.PROFILES:
            key = profile.key
            for old in sg.DIRECTIONS:
                for new in sg.DIRECTIONS:
                    if old == new:
                        continue
                    frames = trot.trajectories[key]
                    n = len(frames[old])
                    same_trot = (old, new) in trot.switches[key]
                    self.assertEqual(same_trot, trot.sources[key][old] is trot.sources[key][new])
                    family = [d for d in sg.DIRECTIONS if trot.sources[key][d] is trot.sources[key][old]]
                    walking_step = max(max(abs(a - b) for a, b in zip(frames[d][i], frames[d][(i + 1) % n]))
                                       for d in family for i in range(n))
                    for start in range(n):
                        trot.start_movement(old)
                        trot.tick()                                  # ease in
                        sent = []
                        for _ in range(start + 1):
                            clock.now += 1.0
                            sent.append(trot.tick()[0])
                        trot.start_movement(new)
                        self.assertEqual(trot.direction, old)       # not straight away
                        if same_trot:
                            # One trot plays both: hand over where the feet meet.
                            for _ in range(n // 2 + 1):
                                clock.now += 1.0
                                sent.append(trot.tick()[0])
                            self.assertEqual(trot.direction, new, (key, old, new, start))
                            for a, b in zip(sent, sent[1:]):
                                self.assertLessEqual(max(abs(x - y) for x, y in zip(a, b)),
                                                     walking_step + 1e-9, (key, old, new, start))
                        else:
                            # Another gait plays the new direction: ease to
                            # standing, then into it as from a stop.
                            before, after = trot.sources[key][old], trot.sources[key][new]
                            clock.now += 1.0
                            self.assertEqual(trot.tick(), (trot.home, before.ease_ms))
                            self.assertEqual(trot.direction, new)
                            clock.now += 1.0
                            self.assertEqual(trot.tick(), (frames[new][0], after.ease_ms))
                            clock.now += 1.0
                            if isinstance(after, sg.TableProfile):  # the turning tables: the clock picks the frame
                                positions, ms = trot.tick()
                                self.assertIn(positions, frames[new])
                                self.assertEqual(ms, 0)
                            else:
                                self.assertEqual(trot.tick(), (frames[new][1], after.frame_ms))
                        self.assertIsNone(trot.pending)
                        trot.stop()
            trot.switch_gait()

    def test_a_turn_taken_back_before_the_handover_is_dropped(self):
        clock = Clock()
        trot = sg.SquroTrot(BIOMIMETIC, clock=clock)
        trot.switch_gait()                                          # fast trot
        trot.start_movement('f')
        trot.tick()
        clock.now += 1.0
        trot.tick()
        trot.start_movement('b')                                    # the backward trot
        self.assertEqual(trot.pending, 'b')
        trot.start_movement('f')                                    # taken back before a tick
        self.assertIsNone(trot.pending)
        for _ in range(30):
            clock.now += 1.0
            self.assertEqual(trot.tick()[1], sg.FAST.frame_ms)
        self.assertEqual(trot.direction, 'f')
        trot.start_movement('l')                                    # turn trot 'l', then 'r'
        trot.tick()
        trot.tick()
        clock.now += 1.0
        trot.tick()
        clock.now += 1.0
        trot.tick()
        self.assertEqual(trot.direction, 'l')
        trot.start_movement('r')
        trot.start_movement('l')
        self.assertIsNone(trot.pending)
        trot.start_movement('r')
        trot.stop()
        self.assertIsNone(trot.pending)

    def test_diagonal_pairs_alternate_and_one_pair_is_always_down(self):
        solvers = BIOMIMETIC.leg_solvers()
        for profile in sg.PROFILES + (sg.REVERSE, sg.TURN):
            frames = sg.build_trot(BIOMIMETIC, profile)['f']
            ground = [sg.walking_stance(s, i, profile)[1] for i, s in enumerate(solvers)]

            def lifted(leg, frame):
                return solvers[leg].fk_solve(*frame[leg * 2: leg * 2 + 2])[1] < ground[leg] - 0.2

            for frame in frames:
                up = [lifted(leg, frame) for leg in range(4)]
                self.assertEqual(up[0], up[3])        # FL with BR
                self.assertEqual(up[1], up[2])        # FR with BL
                self.assertFalse(up[0] and up[1])     # never all four in the air

    def test_feet_travel_the_stride_around_the_reached_stance(self):
        for profile in sg.PROFILES + (sg.REVERSE, sg.TURN):
            for leg, solver in enumerate(BIOMIMETIC.leg_solvers()):
                centre = sg.walking_stance(solver, leg, profile)
                shift = centre[0] - solver.spec.stance[0]
                self.assertAlmostEqual(shift, profile.reach_front if leg < 2 else -profile.reach_hind)
                path = sg.foot_path(centre, +1, profile)
                xs = [x for x, _ in path]
                self.assertAlmostEqual(max(xs) - min(xs), profile.stride, delta=profile.stride / profile.swing + 0.1)
                self.assertAlmostEqual(min(y for _, y in path), centre[1] - peak_lift(profile), delta=0.01)

    def test_eases_in_paces_frames_switches_only_when_stopped(self):
        clock = Clock()
        trot = sg.SquroTrot(BIOMIMETIC, clock=clock)
        self.assertEqual(trot.current_gait, 'TROT')
        self.assertTrue(trot.start_movement('f'))
        self.assertEqual(trot.direction, 'f')
        self.assertFalse(trot.switch_gait())               # not while walking
        positions, ms = trot.tick()
        self.assertEqual(ms, sg.SLOW.ease_ms)
        self.assertIsNone(trot.tick())                     # waits out the ease
        clock.now += sg.SLOW.ease_ms / 1000
        _, ms = trot.tick()
        self.assertEqual(ms, sg.SLOW.frame_ms)
        frame = trot.frame
        trot.start_movement('b')                           # phase carries over
        self.assertEqual(trot.frame, frame)
        home, ms = trot.stop()
        self.assertEqual((home, ms), (sg.standing_positions(BIOMIMETIC), sg.SLOW.ease_ms))
        self.assertTrue(trot.switch_gait())
        self.assertEqual(trot.current_gait, 'TROT_FAST')
        trot.start_movement('f')
        _, ms = trot.tick()
        self.assertEqual(ms, sg.FAST.ease_ms)
        clock.now += sg.FAST.ease_ms / 1000
        _, ms = trot.tick()
        self.assertEqual(ms, sg.FAST.frame_ms)
        self.assertFalse(trot.start_movement('x'))

    def test_every_gait_walks_backward_with_its_own_trot(self):
        # Turning plays tables of its own (TurningTests).
        clock = Clock()
        trot = sg.SquroTrot(BIOMIMETIC, clock=clock)
        self.assertGreater(len(trot.profiles), 2)
        for _ in trot.profiles:
            key = trot.profile.key
            for direction, own in (('b', sg.REVERSE),):
                self.assertIs(trot.sources[key][direction], own)
                frames = sg.build_trot(BIOMIMETIC, own)[direction]
                self.assertEqual(trot.trajectories[key][direction], frames)
                self.assertTrue(trot.start_movement(direction))
                self.assertIs(trot.active, own)
                self.assertEqual(trot.tick(), (frames[0], own.ease_ms))     # eased in from standing
                clock.now += 1.0
                self.assertEqual(trot.tick(), (frames[1], own.frame_ms))
                self.assertEqual(trot.stop(), (trot.home, own.ease_ms))
            self.assertIs(trot.active, trot.profile)
            trot.switch_gait()
        self.assertEqual(trot.current_gait, 'TROT')

    def test_backward_and_turning_trots_were_chosen_for_this_robot(self):
        # Longer strides than the fast trot, still lifted clear of servo sag.
        for profile in (sg.REVERSE, sg.TURN):
            self.assertGreaterEqual(profile.stride, sg.FAST.stride)
            self.assertGreaterEqual(profile.lift, 16.0)
            self.assertEqual(profile.depth, sg.STAND_DEPTH)                # walks where it stands


@unittest.skipUnless(__import__('robot_view').available(), 'mujoco or the model files are not installed')
class SimulatedWalkingTests(unittest.TestCase):
    """S and A/D move the robot on the full MuJoCo model, with any gait selected."""

    def walk(self, direction, **conditions):
        import gait_sim
        trot = sg.SquroTrot(BIOMIMETIC)
        while not isinstance(trot.profile, sg.TableProfile):
            trot.switch_gait()                          # a learned gait selected
        return gait_sim.walk(trot, trot.profile.key, direction, seconds=3.0, **conditions)

    def test_backs_up_and_turns_both_ways(self):
        # As modelled, and with stiff servos on a slippery floor, where the
        # fast trot's backward speed fell to a third.
        for conditions in ({}, {'kp_scale': 1.5, 'friction': 0.6}):
            back = self.walk('b', **conditions)
            self.assertFalse(back['fell'])
            self.assertLess(back['vx'], -80.0, conditions)
            self.assertLess(abs(back['vy']), 15.0, conditions)          # straight back
            self.assertGreater(self.walk('l', **conditions)['wz'], 10.0, conditions)
            self.assertLess(self.walk('r', **conditions)['wz'], -10.0, conditions)


class LearnedGaitTests(unittest.TestCase):
    def learned(self, trot):
        return [p for p in trot.profiles if isinstance(p, sg.TableProfile)]

    def test_every_learned_gait_loads_after_the_trots_slowest_first(self):
        trot = sg.SquroTrot(BIOMIMETIC)
        self.assertEqual(trot.refused, [])
        self.assertEqual([p.key for p in trot.profiles[:2]], ['TROT', 'TROT_FAST'])
        self.assertEqual(len(self.learned(trot)), len(sg.LEARNED))
        learned = self.learned(trot)
        speeds = [p.speed for p in learned]
        self.assertEqual(speeds, sorted(speeds))
        self.assertGreater(speeds[-1], 4 * sg.FAST.speed)
        for p in learned:
            self.assertEqual(set(trot.trajectories[p.key]), set(sg.DIRECTIONS) | {'fl', 'fr'})
            self.assertEqual(trot.trajectories[p.key]['f'], p.frames)
            m = sg.table_margins(BIOMIMETIC, trot.trajectories[p.key]['f'])
            self.assertGreaterEqual(m['change'], sg.CHANGE_POINT_MARGIN, p.key)
            self.assertGreaterEqual(m['clearance'], sg.MIN_CLEARANCE, p.key)
        # The quiet gaits keep every geometric margin of the trots; the fast
        # ones bring the front and hind legs closer and say so.
        self.assertTrue(all(not p.warnings for p in learned if 'quiet' in p.title))
        self.assertTrue(all(any('hanging' in w for w in p.warnings) for p in learned if 'quiet' not in p.title))

    def test_tables_use_the_guis_joint_order_and_angles(self):
        # A table's stance is the training model's zero pose: it must be the
        # GUI's mounting pose, servo for servo.
        mount = BIOMIMETIC.mount_positions()
        turning = {sg.TURN_FILE.format(side) for side in ('left', 'right')}
        for filename in {f for f, _, _ in sg.LEARNED} | turning:
            stance = json.loads((Path(sg.GAIT_DIR) / filename).read_text())['stance']
            for a, b in zip(stance, mount):
                self.assertAlmostEqual(a, b, delta=0.1, msg=filename)

    def test_a_table_with_swapped_joints_is_refused_not_the_trots(self):
        swapped = sg.TableProfile(*sg.LEARNED[0])
        swapped.frames = [[frame[i ^ 1] for i in range(8)] for frame in swapped.frames]
        with self.assertRaises(ValueError):
            sg.build_table(BIOMIMETIC, swapped)
        with patch.object(sg, 'LEARNED', sg.LEARNED[:1] + (('missing.json', 0.1, 'missing gait'),)):
            trot = sg.SquroTrot(BIOMIMETIC)
        self.assertEqual([p.key for p in trot.profiles][:2], ['TROT', 'TROT_FAST'])
        self.assertEqual(len(self.learned(trot)), 1)
        self.assertEqual(len(trot.refused), 1)
        self.assertIn('missing gait 0.10 m/s', trot.refused[0])

    def test_learned_gait_eases_in_then_follows_the_clock(self):
        clock = Clock()
        trot = sg.SquroTrot(BIOMIMETIC, clock=clock)
        while not isinstance(trot.profile, sg.TableProfile):
            self.assertTrue(trot.switch_gait())
        p = trot.profile
        self.assertTrue(trot.start_movement('f'))
        self.assertEqual(trot.tick(), (p.ramp[0], p.ease_ms))
        self.assertIsNone(trot.tick())                     # waits out the ease
        clock.now += p.ease_ms / 1000
        self.assertIsNone(trot.tick())                     # the ramp starts where the ease ended
        clock.now += 0.0051
        self.assertEqual(trot.tick(), (p.ramp[1], 0))      # move time 0: no servo profile
        self.assertIsNone(trot.tick())                     # nothing new within the same 5 ms
        clock.now += 0.0123                                # a late loop skips a frame, not the beat
        self.assertEqual(trot.tick(), (p.ramp[3], 0))
        clock.now += sg.TABLE_RAMP_S                       # then the table, in the same phase
        count = len(p.ramp) + 3
        self.assertEqual(trot.tick(), (p.frames[count % len(p.frames)], 0))
        clock.now += p.cycle_s + 0.005                     # wraps around the cycle
        self.assertEqual(trot.tick(), (p.frames[(count + 1) % len(p.frames)], 0))
        self.assertFalse(trot.switch_gait())               # not while walking
        self.assertEqual(trot.stop(), (sg.standing_positions(BIOMIMETIC), p.ease_ms))
        for _ in range(len(trot.profiles) - trot.index):
            trot.switch_gait()
        self.assertEqual(trot.current_gait, 'TROT')        # G wraps round to the slow trot

    def test_learned_gait_grows_from_its_mean_pose_into_the_table(self):
        # A table is a gait already at speed; from standing it starts with no
        # swing and grows to the full table over TABLE_RAMP_S, in its own phase.
        trot = sg.SquroTrot(BIOMIMETIC)
        for p in self.learned(trot):
            frames, ramp = p.frames, p.ramp
            self.assertEqual(len(ramp), round(sg.TABLE_RAMP_S * 1000 / p.frame_ms))
            mean = [sum(f[j] for f in frames) / len(frames) for j in range(8)]
            for a, b in zip(ramp[0], mean):
                self.assertAlmostEqual(a, b)
            swing = [max(abs(a - m) for a, m in zip(pose, mean)) /
                     max(abs(a - m) for a, m in zip(frames[k % len(frames)], mean))
                     for k, pose in enumerate(ramp)]
            self.assertTrue(all(b >= a - 1e-9 for a, b in zip(swing, swing[1:])), p.key)
            last = ramp[-1]
            following = frames[len(ramp) % len(frames)]
            self.assertLess(max(abs(a - b) for a, b in zip(last, following)),
                            max(abs(a - b) for a, b in zip(frames[0], frames[1])) + 1.0, p.key)

    def test_from_a_learned_gait_backward_passes_through_standing(self):
        clock = Clock()
        trot = sg.SquroTrot(BIOMIMETIC, clock=clock)
        while not isinstance(trot.profile, sg.TableProfile):
            trot.switch_gait()
        p = trot.profile
        trot.start_movement('f')
        trot.tick()
        clock.now += p.ease_ms / 1000 + 0.012
        self.assertEqual(trot.tick()[1], 0)                # streaming the table
        self.assertTrue(trot.start_movement('b'))
        self.assertEqual(trot.direction, 'f')              # not straight away
        clock.now += 0.001
        self.assertEqual(trot.tick(), (trot.home, p.ease_ms))
        self.assertIsNone(trot.tick())                     # waits out the ease
        backward = trot.trajectories[p.key]['b']
        clock.now += p.ease_ms / 1000
        self.assertEqual(trot.tick(), (backward[0], sg.REVERSE.ease_ms))
        clock.now += sg.REVERSE.ease_ms / 1000
        self.assertEqual(trot.tick(), (backward[1], sg.REVERSE.frame_ms))
        self.assertEqual(trot.stop(), (trot.home, sg.REVERSE.ease_ms))

    def test_a_stopped_learned_gait_starts_afresh_on_another_clock(self):
        # gait_sim plays one trot in one simulation after another, each
        # clock starting from zero.
        clock = Clock()
        trot = sg.SquroTrot(BIOMIMETIC, clock=clock)
        while not isinstance(trot.profile, sg.TableProfile):
            trot.switch_gait()
        p = trot.profile
        for start in (10.0, 0.0):
            clock.now = start
            trot.start_movement('f')
            trot.tick()
            clock.now += p.ease_ms / 1000 + 0.006
            self.assertEqual(trot.tick(), (p.ramp[1], 0), start)
            trot.stop()

    def test_learned_gait_send_rate_can_be_lowered(self):
        clock = Clock()
        trot = sg.SquroTrot(BIOMIMETIC, clock=clock)
        while not isinstance(trot.profile, sg.TableProfile):
            trot.switch_gait()
        p = trot.profile
        trot.start_movement('f')
        trot.tick()
        clock.now += p.ease_ms / 1000
        sent = []
        with patch.object(sg, 'TABLE_SEND_MS', 20.0):      # 50 Hz, as in training
            for _ in range(200):                           # 0.2 s of a 1 ms loop
                clock.now += 0.001
                step = trot.tick()
                if step:
                    sent.append((clock.now, step[0]))
        self.assertIn(len(sent), (9, 10))
        self.assertTrue(all(b[0] - a[0] >= 0.020 - 1e-9 for a, b in zip(sent, sent[1:])))
        self.assertEqual(sent[0][1], p.ramp[1])            # still picked by the clock


# On the full model over friction 0.4 to 1.2 the spin turns at 36 deg/s or more
# and the curve at 37 deg/s and 97 mm/s or more, at stiffness x0.8 and x1.
MIN_TURN = {'l': 30.0, 'r': 30.0, 'fl': 30.0, 'fr': 30.0}   # deg/s
MIN_CURVE_VX = 80.0                                         # mm/s along the path
MAX_SPIN_DRIFT = 30.0                                       # mm/s


class TurningTests(unittest.TestCase):
    def test_every_gait_turns_and_curves_with_the_turning_tables(self):
        trot = sg.SquroTrot(BIOMIMETIC)
        self.assertEqual(trot.refused, [])
        for p in trot.profiles:
            sources = trot.sources[p.key]
            self.assertEqual(set(sources), set(sg.DIRECTIONS) | {'fl', 'fr'})
            for direction, side, vx in (('l', 'left', 0.0), ('r', 'right', 0.0),
                                        ('fl', 'left', sg.CURVE_VX), ('fr', 'right', sg.CURVE_VX)):
                table = sg.TableProfile(sg.TURN_FILE.format(side), vx, 'x')
                self.assertIsInstance(sources[direction], sg.TableProfile)
                self.assertEqual(trot.trajectories[p.key][direction], table.frames, direction)
                m = sg.table_margins(BIOMIMETIC, table.frames)
                self.assertGreaterEqual(m['change'], sg.CHANGE_POINT_MARGIN, direction)
                self.assertGreaterEqual(m['clearance'], sg.MIN_CLEARANCE, direction)
            # No two tables hand over mid-cycle: changing passes through standing.
            self.assertFalse(any(isinstance(sources[a], sg.TableProfile) for a, _ in trot.switches[p.key]))
        # The legs come closer than the trots allow: said once, at startup.
        self.assertTrue(any('hanging' in w for w in trot.turn_warnings))

    def test_q_curves_and_a_change_passes_through_standing(self):
        clock = Clock()
        trot = sg.SquroTrot(BIOMIMETIC, clock=clock)
        key = trot.profile.key                                 # the slow trot
        curve = trot.sources[key]['fl']
        self.assertTrue(trot.start_movement('fl_0.75'))        # Q, and the joystick's diagonals
        self.assertIs(trot.active, curve)
        self.assertEqual(trot.tick(), (curve.frames[0], curve.ease_ms))
        clock.now += curve.ease_ms / 1000 + 0.006
        self.assertEqual(trot.tick(), (curve.frames[1], 0))   # streamed like a learned gait
        self.assertTrue(trot.start_movement('f'))              # W while curving
        clock.now += 0.001
        self.assertEqual(trot.tick(), (trot.home, curve.ease_ms))
        clock.now += curve.ease_ms / 1000
        self.assertEqual(trot.tick(), (trot.trajectories[key]['f'][0], sg.SLOW.ease_ms))
        self.assertTrue(trot.start_movement('r'))              # D: the spin table, after standing
        clock.now += sg.SLOW.ease_ms / 1000 + 0.001
        self.assertEqual(trot.tick(), (trot.home, sg.SLOW.ease_ms))
        clock.now += sg.SLOW.ease_ms / 1000
        spin = trot.sources[key]['r']
        self.assertEqual(trot.tick(), (spin.frames[0], spin.ease_ms))

    def test_without_the_tables_the_trot_turns_and_q_walks_straight(self):
        with patch.object(sg, 'TURN_FILE', 'missing_{}.json'):
            trot = sg.SquroTrot(BIOMIMETIC)
        self.assertEqual(len(trot.refused), 1)
        self.assertIn('turning tables', trot.refused[0])
        for p in trot.profiles:
            self.assertIs(trot.sources[p.key]['l'], sg.TURN)
            self.assertTrue(trot.start_movement('fl_0.75'))
            self.assertEqual(trot.direction, 'f')
            trot.stop()
            trot.switch_gait()


@unittest.skipUnless(__import__('robot_view').available(), 'mujoco or the model files are not installed')
class SimulatedTurningTests(unittest.TestCase):
    """A/D and Q/E on the full MuJoCo model, at the measured servo stiffness and 20 % softer."""

    def test_turns_and_curves_both_ways(self):
        import gait_sim
        trot = sg.SquroTrot(BIOMIMETIC)
        for kp in (1.0, 0.8):
            for direction, sign in (('l', 1), ('r', -1), ('fl', 1), ('fr', -1)):
                with self.subTest(kp=kp, direction=direction):
                    result = gait_sim.walk(trot, trot.profile.key, direction, seconds=3.0, kp_scale=kp)
                    self.assertFalse(result['fell'])
                    self.assertGreater(sign * result['wz'], MIN_TURN[direction], result)
                    if len(direction) == 2:
                        self.assertGreater(result['vx'], MIN_CURVE_VX, result)    # curving, not spinning
                    else:
                        self.assertLess(abs(result['vx']), MAX_SPIN_DRIFT, result)


class GuiTests(Home):
    def run_gui(self, link, frames, held, script=None, argv=('--legs', 'BIOMIMETIC'),
                direction='f'):
        frame = [0]
        script = script or {}

        def events():
            frame[0] += 1
            if frame[0] >= frames:
                return [pygame.event.Event(pygame.QUIT)]
            return script.get(frame[0], [])

        pygame.init()
        with patch.object(InputHandler, 'is_movement_input', side_effect=lambda: held('move', frame[0])), \
             patch.object(InputHandler, 'is_action_pressed', side_effect=lambda n: held(n, frame[0])), \
             patch.object(InputHandler, 'head_direction', side_effect=lambda: held('head', frame[0]) or 0), \
             patch.object(InputHandler, 'get_movement_direction', return_value=direction), \
             patch('espnow.q8_espnow', return_value=link), \
             patch('helpers.XiaoPortFinder.validate', return_value=True), \
             patch.object(pygame.event, 'get', side_effect=events), \
             patch('time.sleep'), \
             patch.object(sys, 'argv', ['operate.py', 'mock-port', *argv]):
            runpy.run_path(str(ROOT / 'ratbot' / 'operate.py'), run_name='__main__')
        pygame.quit()

    def test_trot_only_after_standing_then_back_to_the_stance(self):
        link = FakeLink(RESTING, SQURO_WALLS)
        standing_at = []
        held = lambda name, n: (name == 'move' and (5 <= n <= 9 or 700 <= n <= 950))
        self.run_gui(link, 1000, held, script={12: key(pygame.K_t), 760: key(pygame.K_t)})
        moves = [c for c in link.calls if c[0] == 'move']
        # Before T nothing moved, even with W held.
        first_arm = link.kinds().index('arm')
        self.assertFalse(any(c[0] == 'move' for c in link.calls[:first_arm]))
        trot = [c for c in moves if c[2] in (sg.SLOW.frame_ms, sg.SLOW.ease_ms)]
        self.assertTrue(any(c[2] == sg.SLOW.frame_ms for c in trot), 'no trot frames were sent')
        ease = [i for i, c in enumerate(moves) if c[2] == sg.SLOW.ease_ms]
        self.assertGreaterEqual(len(ease), 2)                         # ease in, ease out
        self.assertEqual(moves[ease[-1]][1], sg.standing_positions(BIOMIMETIC))
        # T while walking did not start lying down; no head key, no head command.
        self.assertEqual(link.calls[-1], ('torque', 0))
        self.assertNotIn('head', link.kinds())

    def test_g_switches_to_the_fast_trot_while_standing(self):
        link = FakeLink(RESTING, SQURO_WALLS)
        held = lambda name, n: name == 'move' and 700 <= n <= 900
        self.run_gui(link, 950, held, script={12: key(pygame.K_t), 650: key(pygame.K_g)})
        durations = [c[2] for c in link.calls if c[0] == 'move']
        self.assertIn(sg.FAST.frame_ms, durations, 'no fast trot frames were sent')
        self.assertNotIn(sg.SLOW.frame_ms, durations)
        self.assertEqual(durations[-1], sg.FAST.ease_ms)          # eased back to standing

    def test_g_reaches_the_learned_gaits_and_w_streams_them(self):
        link = FakeLink(RESTING, SQURO_WALLS)
        held = lambda name, n: name == 'move' and 700 <= n <= 900
        self.run_gui(link, 950, held, script={12: key(pygame.K_t), 650: key(pygame.K_g),
                                              655: key(pygame.K_g)})
        quiet = sg.TableProfile(*sg.LEARNED[0])
        moves = [c for c in link.calls if c[0] == 'move']
        streamed = [c for c in moves if c[2] == 0]
        self.assertGreater(len(streamed), 10, 'no learned gait frames were sent')
        self.assertTrue(all(c[1] in quiet.ramp or c[1] in quiet.frames for c in streamed))
        self.assertIn((quiet.ramp[0], quiet.ease_ms), [(c[1], c[2]) for c in moves])    # eased in
        self.assertEqual((moves[-1][1], moves[-1][2]),
                         (sg.standing_positions(BIOMIMETIC), quiet.ease_ms))      # eased back
        self.assertNotIn(sg.SLOW.frame_ms, [c[2] for c in moves])

    def test_with_a_learned_gait_selected_s_walks_backward(self):
        link = FakeLink(RESTING, SQURO_WALLS)
        held = lambda name, n: name == 'move' and 700 <= n <= 900
        self.run_gui(link, 950, held, script={12: key(pygame.K_t), 650: key(pygame.K_g),
                                              655: key(pygame.K_g)}, direction='b')
        backward = sg.build_trot(BIOMIMETIC, sg.REVERSE)['b']
        moves = [c for c in link.calls if c[0] == 'move']
        frames = [c for c in moves if c[2] == sg.REVERSE.frame_ms]
        self.assertGreater(len(frames), 10, 'no backward frames were sent')
        self.assertTrue(all(c[1] in backward for c in frames))
        self.assertIn((backward[0], sg.REVERSE.ease_ms), [(c[1], c[2]) for c in moves])   # eased in
        self.assertEqual((moves[-1][1], moves[-1][2]),
                         (sg.standing_positions(BIOMIMETIC), sg.REVERSE.ease_ms))      # eased back
        self.assertNotIn(0, [c[2] for c in moves])                 # no learned frames

    def test_q_e_and_a_d_stream_the_turning_tables_and_the_panel_names_them(self):
        # Q sends 'fl_0.75'; the panel drew the walking state and crashed on it.
        trot = sg.SquroTrot(BIOMIMETIC)
        for direction, own in (('fl_0.75', 'fl'), ('fr_0.75', 'fr'), ('l', 'l'), ('r', 'r')):
            with self.subTest(direction=direction):
                link = FakeLink(RESTING, SQURO_WALLS)
                held = lambda name, n: name == 'move' and 700 <= n <= 900
                self.run_gui(link, 950, held, script={12: key(pygame.K_t)}, direction=direction)
                table = trot.sources[trot.profile.key][own]
                moves = [c for c in link.calls if c[0] == 'move']
                streamed = [c for c in moves if c[2] == 0]
                self.assertGreater(len(streamed), 10, 'no turning frames were sent')
                self.assertTrue(all(c[1] in table.frames for c in streamed))
                self.assertEqual((moves[-1][1], moves[-1][2]),
                                 (sg.standing_positions(BIOMIMETIC), table.ease_ms))   # eased back

    def test_the_turning_frames_keep_their_pace_while_the_window_redraws_slowly(self):
        # A slow display's flip held the loop 30 ms; the spin needs a frame
        # every 5 ms, so its frames come from their own thread.
        import itertools, threading, time
        link = FakeLink(RESTING, SQURO_WALLS)
        sent, move_all = [], link.move_all
        def timed(positions, duration=0, record=True):
            if duration == 0:
                sent.append(time.monotonic())
            return move_all(positions, duration, record)
        link.move_all = timed
        flips, slow = itertools.count(), threading.Event()
        held = lambda name, n: name == 'move' and 700 <= n <= 760
        with patch.object(pygame.display, 'flip', side_effect=lambda: next(flips) >= 690 and slow.wait(0.03)):
            self.run_gui(link, 800, held, script={12: key(pygame.K_t)}, direction='l')
        gaps = sorted(b - a for a, b in zip(sent, sent[1:]))
        self.assertGreater(len(sent), 150, 'the turn was not streamed')
        self.assertLess(gaps[len(gaps) // 2], 0.007)
        self.assertLess(gaps[int(len(gaps) * 0.95)], 0.012)

    def test_head_arrows_stay_inside_the_limits(self):
        link = FakeLink(RESTING, SQURO_WALLS)
        held = lambda name, n: (1 if name == 'head' and 5 <= n <= 400 else 0)
        self.run_gui(link, 420, held)
        heads = [c for c in link.calls if c[0] == 'head']
        self.assertTrue(heads)
        low, high = hc.DEFAULT_LIMITS
        self.assertTrue(all(low <= deg <= high for _, deg, _ in heads))
        self.assertAlmostEqual(abs(heads[-1][1]), 15.0)
        self.assertFalse(any(c[0] in ('move', 'arm') for c in link.calls))
        self.assertNotIn(('torque', 1), link.calls)

    def test_detection_measures_head_limits_for_the_session(self):
        link = FakeLink(HANGING, SQURO_WALLS)
        self.run_gui(link, 60, lambda name, n: 0, argv=(),
                     script={5: key(pygame.K_RETURN), 40: key(pygame.K_DOWN),
                             42: key(pygame.K_RETURN)})
        saved = json.loads((Path(self.home.name) / 'head.json').read_text())
        self.assertTrue(saved['measured'])
        self.assertAlmostEqual(saved['limits'][0], -32 + 8, delta=0.2)
        self.assertAlmostEqual(saved['limits'][1], 41 - 8, delta=0.2)


if __name__ == '__main__':
    unittest.main()
