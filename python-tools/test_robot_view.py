"""The live MuJoCo model view: joint mapping, ground contact, and its place in the GUI."""
import os
os.environ.setdefault('SDL_VIDEODRIVER', 'dummy')
os.environ.setdefault('SDL_AUDIODRIVER', 'dummy')
import math
import random
import sys
import time
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'ratbot'))
sys.path.insert(0, str(ROOT))
import numpy as np
import pygame
import espnow
import imu_walk as iw
import robot_view as rv
import squro_gait as sg
from control_panel import ControlPanel
from leg_designs import BIOMIMETIC
from stand_up import StandUp

# A spot on the 3D view away from the steering knob.
PICTURE_SPOT = (500, 300)
needs_mujoco = unittest.skipUnless(rv.available(), 'mujoco or the model files are not installed')


class ProfileTests(unittest.TestCase):
    def test_moves_follow_the_servo_profile(self):
        self.assertEqual(rv.profile_fraction(0.0), 0.0)
        self.assertEqual(rv.profile_fraction(1.0), 1.0)
        self.assertAlmostEqual(rv.profile_fraction(0.5), 0.5)
        samples = [rv.profile_fraction(i / 100) for i in range(101)]
        self.assertEqual(samples, sorted(samples))
        # Slow at both ends, a third of the move time each.
        self.assertLess(samples[10], 0.1 / 2)
        self.assertGreater(samples[90], 1 - 0.1 / 2)

    def test_a_new_command_starts_where_the_last_one_has_got_to(self):
        motion = rv.Motion([0.0])
        motion.go([10.0], 100, now=0.0)
        self.assertAlmostEqual(motion.at(0.05)[0], 5.0)
        motion.go([0.0], 0, now=0.05)
        self.assertEqual(motion.at(0.05), [0.0])
        motion.go([20.0], 200, now=1.0)
        self.assertEqual(motion.at(0.9), [0.0])
        self.assertEqual(motion.at(5.0), [20.0])


class ListenerTests(unittest.TestCase):
    def test_every_leg_command_sent_reaches_the_listeners_in_model_terms(self):
        with patch('serial.Serial'):
            link = espnow.q8_espnow('mock')
        heard = []
        link.add_listener(lambda angles, ms: heard.append((angles, ms)))
        link.turn_offsets = [1, 0, 0, 0, 0, 0, 0, -1]
        pose = [float(i) for i in range(8)]
        self.assertTrue(link.move_all(pose, 40, False))
        self.assertEqual(heard, [(pose, 40)])                 # before the whole-turn offsets
        sent = link.serialHandler.write.call_args[0][0].decode()
        self.assertTrue(sent.startswith('360.00,1.00,'))
        link.serialHandler.write.side_effect = OSError
        self.assertFalse(link.move_all(pose, 40, False))
        self.assertEqual(len(heard), 1)                       # nothing went out, nothing heard


@needs_mujoco
class RigTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import mujoco
        cls.mujoco = mujoco
        cls.model = rv.load_model((320, 240))
        cls.rig = rv.Rig(cls.model, BIOMIMETIC)
        cls.data = mujoco.MjData(cls.model)

    def place(self, angles, head=0.0):
        self.data.qpos[:] = self.rig.qpos(angles, head)
        self.mujoco.mj_kinematics(self.model, self.data)

    def feet(self):
        """Lowest point of each foot's contact geometry, FL FR BL BR, in m."""
        mj = self.mujoco
        joint = lambda prefix: mj.mj_name2id(self.model, mj.mjtObj.mjOBJ_JOINT, f'{prefix}_BRG_F_ulna')
        bodies = [self.model.jnt_bodyid[joint(prefix)] for prefix in rv.LEGS]
        lowest = {}
        for g in range(self.model.ngeom):
            body = self.model.geom_bodyid[g]
            if body not in bodies or not self.model.geom_contype[g]:
                continue
            rotation, size = self.data.geom_xmat[g].reshape(3, 3), self.model.geom_size[g]
            kind = self.model.geom_type[g]
            if kind == mj.mjtGeom.mjGEOM_SPHERE:
                reach = size[0]
            elif kind == mj.mjtGeom.mjGEOM_CAPSULE:
                reach = abs(rotation[2, 2]) * size[1] + size[0]
            elif kind == mj.mjtGeom.mjGEOM_CYLINDER:
                reach = abs(rotation[2, 2]) * size[1] + math.hypot(rotation[2, 0], rotation[2, 1]) * size[0]
            else:
                reach = abs(rotation[2, :]) @ size[:3]
            lowest[body] = min(lowest.get(body, math.inf), self.data.geom_xpos[g][2] - reach)
        return [lowest[b] for b in bodies]

    def test_cad_pose_is_the_mounting_pose(self):
        for leg, rig in zip(range(4), self.rig.legs):
            mount = BIOMIMETIC.leg_solvers()[leg].mount_pose
            self.assertAlmostEqual(rig['cad'][0], mount[0], delta=0.05)
            self.assertAlmostEqual(rig['cad'][1], mount[1], delta=0.05)
        # Left legs turn about +y, right legs about -y.
        self.assertEqual([r['sign'] for r in self.rig.legs], [1.0, -1.0, 1.0, -1.0])

    def test_the_loop_pins_close_anywhere_in_the_range(self):
        rng = random.Random(3)
        mount = BIOMIMETIC.mount_positions()
        for _ in range(50):
            self.place([m + rng.uniform(-30, 30) for m in mount])
            self.assertLess(self.rig.loop_residual(self.data), 1e-7)

    def test_elbows_and_knees_sit_where_the_solver_puts_them(self):
        mj = self.mujoco
        trot = sg.SquroTrot(BIOMIMETIC, profiles=[sg.FAST])
        frame = trot.trajectories['TROT_FAST']['f'][5]
        self.place(frame)
        base = mj.mj_name2id(self.model, mj.mjtObj.mjOBJ_BODY, 'base')
        rotation = self.data.xmat[base].reshape(3, 3)
        for leg, (prefix, solver) in enumerate(zip(rv.LEGS, BIOMIMETIC.leg_solvers())):
            def local(name):
                j = mj.mj_name2id(self.model, mj.mjtObj.mjOBJ_JOINT, name)
                return rotation.T @ (self.data.xanchor[j] - self.data.xpos[base]) * 1000
            shoulder, knee = local(f'{prefix}_SERVO_shoulder_B'), local(f'{prefix}_BRG_F_ulna')
            expected = solver.pivots(*frame[leg * 2: leg * 2 + 2])['E']
            self.assertAlmostEqual(knee[0] - shoulder[0], expected[0], delta=0.1)
            self.assertAlmostEqual(-(knee[2] - shoulder[2]), expected[1], delta=0.1)

    def test_standing_feet_rest_on_the_floor(self):
        self.place(sg.standing_positions(BIOMIMETIC))
        for z in self.feet():
            self.assertAlmostEqual(z, 0.0, delta=2e-5)
        # The socks reach a little below the gaits' foot model (squro_solver), the front ones further.
        self.assertAlmostEqual(self.data.qpos[self.rig.base + 2], sg.STAND_DEPTH / 1000, delta=0.004)
        height, pitch, roll, feet = self.rig.footing(sg.standing_positions(BIOMIMETIC))
        self.assertEqual(roll, 0.0)
        self.assertLess(abs(math.degrees(pitch)), 1.5)
        self.assertEqual([round(foot[1], 5) for foot in feet], [0.0] * 4)

    def test_a_trot_frame_stands_on_one_diagonal_and_lifts_the_other(self):
        trot = sg.SquroTrot(BIOMIMETIC, profiles=[sg.FAST])
        frames = trot.trajectories['TROT_FAST']['f']
        swing_peak = (sg.FAST.swing - 1) // 2               # FL and BR highest here
        self.place(frames[swing_peak])
        fl, fr, bl, br = self.feet()
        self.assertAlmostEqual(fr, 0.0, delta=2e-5)
        self.assertAlmostEqual(bl, 0.0, delta=2e-5)
        self.assertAlmostEqual(fl * 1000, sg.FAST.lift, delta=3.0)
        self.assertAlmostEqual(br * 1000, sg.FAST.lift, delta=3.0)

    def test_the_body_tilts_to_rest_on_its_lowest_feet(self):
        # Front legs straighter than the hind ones: the nose comes up.
        positions = []
        for leg, solver in enumerate(BIOMIMETIC.leg_solvers()):
            depth = 72.0 if leg < 2 else 58.0
            q1, q2, ok = solver.ik_solve(solver.spec.stance[0], depth - solver.contact_radius)
            self.assertTrue(ok)
            positions += [float(q1), float(q2)]
        self.place(positions)
        quat = self.data.qpos[self.rig.base + 3: self.rig.base + 7]
        self.assertLess(quat[2], 0.0)                         # turned nose up about +y
        self.assertLess(min(self.feet()), 2e-4)
        for z in self.feet():
            self.assertGreater(z, -2e-4)

    def test_the_imu_lean_tilts_the_body_onto_its_lowest_foot(self):
        stand = sg.standing_positions(BIOMIMETIC)
        self.data.qpos[:] = self.rig.qpos(stand, gravity=(0.0, 0.0, -1.0))
        self.mujoco.mj_kinematics(self.model, self.data)
        self.assertAlmostEqual(min(self.feet()), 0.0, delta=1e-6)
        roll, pitch = math.radians(8), math.radians(-5)         # right side down, nose up
        gravity = (math.sin(pitch), -math.cos(pitch) * math.sin(roll), -math.cos(pitch) * math.cos(roll))
        for got, want in zip(rv.lean_angles(gravity), (roll, pitch)):
            self.assertAlmostEqual(got, want)
        self.data.qpos[:] = self.rig.qpos(stand, gravity=gravity, place=(0.4, -0.2, math.radians(90)))
        self.mujoco.mj_kinematics(self.model, self.data)
        base = self.mujoco.mj_name2id(self.model, self.mujoco.mjtObj.mjOBJ_BODY, 'base')
        axes = self.data.xmat[base].reshape(3, 3)                # columns: the body's x, y, z in the world
        self.assertGreater(axes[1, 0], 0.99)                      # heading 90 deg: the nose along +y
        self.assertAlmostEqual(axes[2, 0], -math.sin(pitch), delta=1e-9)
        self.assertAlmostEqual(axes[2, 1], math.cos(pitch) * math.sin(roll), delta=1e-9)
        self.assertEqual(list(self.data.qpos[self.rig.base: self.rig.base + 2]), [0.4, -0.2])
        fl, fr, bl, br = self.feet()
        self.assertAlmostEqual(min(fl, fr, bl, br), 0.0, delta=1e-3)
        self.assertGreater(min(fl, fr, bl, br), -1e-3)
        self.assertLess(fr, fl)                                   # the right feet lower than the left
        self.assertLess(br, bl)

    def test_a_positive_head_angle_turns_the_nose_left(self):
        mj = self.mujoco
        head = self.model.jnt_bodyid[mj.mj_name2id(self.model, mj.mjtObj.mjOBJ_JOINT, rv.HEAD_JOINT)]
        self.place(sg.standing_positions(BIOMIMETIC), 0.0)
        centre = self.data.xmat[head].reshape(3, 3).copy()
        self.place(sg.standing_positions(BIOMIMETIC), 30.0)
        turned = self.data.xmat[head].reshape(3, 3)
        change = turned @ centre.T                            # in the world (= body) frame
        yaw = math.degrees(math.atan2(change[1, 0], change[0, 0]))
        self.assertAlmostEqual(yaw, 30.0, delta=0.5)


class MoveTests(unittest.TestCase):
    """rigid_move: the body's move that holds the points it stands on still."""
    def test_feet_pushed_back_carry_the_body_forward(self):
        before = np.array([[0.08, 0.04], [-0.05, -0.04]])
        forward, left, turn = rv.rigid_move(before, before - [0.004, 0.0], np.ones(2))
        self.assertAlmostEqual(forward, 0.004)
        self.assertAlmostEqual(left, 0.0)
        self.assertAlmostEqual(turn, 0.0)

    def test_left_feet_pushed_back_and_right_ones_forward_turn_it_right(self):
        before = np.array([[0.08, 0.04], [-0.05, -0.04]])          # front left, hind right
        forward, left, turn = rv.rigid_move(before, before + [[-0.003, 0.0], [0.003, 0.0]], np.ones(2))
        self.assertLess(turn, -0.01)
        self.assertLess(abs(forward), 0.001)

    def test_it_stays_put_with_nothing_to_stand_on_or_a_foot_that_jumps(self):
        before = np.array([[0.08, 0.04], [-0.05, -0.04]])
        self.assertEqual(rv.rigid_move(before, before - [0.004, 0.0], np.zeros(2)), (0.0, 0.0, 0.0))
        self.assertEqual(rv.rigid_move(before, before - [rv.JUMP * 1.5, 0.0], np.ones(2)), (0.0, 0.0, 0.0))
        # On a single foot it does not turn.
        forward, left, turn = rv.rigid_move(before, before + [[0.0, 0.0], [0.003, 0.002]], np.array([0.0, 1.0]))
        self.assertEqual(turn, 0.0)
        self.assertAlmostEqual(forward, -0.003)
        self.assertAlmostEqual(left, -0.002)

    def test_moves_add_up(self):
        place = rv.walked((1.0, 2.0, math.pi / 2), (0.1, 0.0, -math.pi / 2))
        for got, want in zip(place, (1.0, 2.1, 0.0)):
            self.assertAlmostEqual(got, want)
        both = rv.walked((0.1, 0.0, math.pi / 2), (0.1, 0.0, 0.0))
        for got, want in zip(both, (0.1, 0.1, math.pi / 2)):
            self.assertAlmostEqual(got, want)


@needs_mujoco
class StepsTests(unittest.TestCase):
    """Steps: the body walks over the floor as its planted feet push it."""
    @classmethod
    def setUpClass(cls):
        cls.rig = rv.Rig(rv.load_model((320, 240)), BIOMIMETIC)

    def walk(self, direction, seconds=3.0):
        """Play a gait as the GUI sends it, through the servo profile, and follow its steps every STEP_S: (the body's
        place, the time it walked after the ease, the trot)."""
        ms = [0]
        trot = sg.SquroTrot(BIOMIMETIC, clock=lambda: 100.0 + ms[0] / 1000.0, profiles=[sg.FAST])
        motion, steps = rv.Motion(trot.home), rv.Steps(self.rig)
        self.assertIsNone(steps.step(trot.home))
        self.assertTrue(trot.start_movement(direction))
        place, eased = (0.0, 0.0, 0.0), None
        while ms[0] < seconds * 1000:
            step = trot.tick()                                # every millisecond, as the GUI's frame thread
            if step:
                motion.go(step[0], step[1], ms[0] / 1000.0)
                eased = eased or ms[0] / 1000.0 + trot.active.ease_ms / 1000.0
            ms[0] += 1
            if ms[0] % round(rv.STEP_S * 1000) == 0:
                place = rv.walked(place, steps.step(motion.at(ms[0] / 1000.0)))
        return place, ms[0] / 1000.0 - eased, trot

    def test_standing_still_it_stays_put(self):
        steps = rv.Steps(self.rig)
        stand = sg.standing_positions(BIOMIMETIC)
        self.assertIsNone(steps.step(stand))
        for _ in range(5):
            self.assertEqual(steps.step(stand), (0.0, 0.0, 0.0))

    def test_the_fast_trot_walks_straight_ahead_at_its_speed(self):
        (x, y, heading), seconds, _ = self.walk('f')
        self.assertAlmostEqual(x * 1000 / seconds, sg.FAST.speed, delta=0.15 * sg.FAST.speed)
        self.assertLess(abs(y), 0.003)
        self.assertLess(abs(math.degrees(heading)), 1.0)

    def test_the_backward_trot_walks_back(self):
        (x, y, heading), seconds, _ = self.walk('b')
        self.assertAlmostEqual(-x * 1000 / seconds, sg.REVERSE.speed, delta=0.15 * sg.REVERSE.speed)
        self.assertLess(abs(math.degrees(heading)), 1.0)

    def test_turning_on_the_spot_turns_it_that_way(self):
        for direction, sign in (('l', 1.0), ('r', -1.0)):
            with self.subTest(direction=direction):
                (x, y, heading), seconds, trot = self.walk(direction)
                rate = math.degrees(heading) / seconds
                # On the full model it turns at about 50 deg/s, drifting 15 mm/s.
                self.assertAlmostEqual(rate, sign * math.degrees(abs(trot.active.turn_rate)), delta=15.0)
                self.assertLess(math.hypot(x, y), 0.1)

    def test_springy_gaits_move_as_on_the_full_model(self):
        clock = [10.0]
        trot = sg.SquroTrot(BIOMIMETIC, clock=lambda: clock[0], profiles=[sg.FAST])
        self.assertIsNone(trot.motion())
        trot.start_movement('f')
        trot.tick()
        clock[0] += 1.0
        self.assertIsNone(trot.motion())                      # a trot: its feet tell
        trot.stop()
        trot.start_movement('fl')
        trot.tick()                                           # the ease to the curve's first frame
        self.assertIsNone(trot.motion())
        clock[0] += trot.active.ease_ms / 1000.0 + 0.1
        trot.tick()
        speed, rate = trot.motion()
        self.assertAlmostEqual(speed, trot.active.speed / 1000.0)
        self.assertAlmostEqual(rate, trot.active.turn_rate)
        self.assertGreater(speed, 0.1)                        # forward, curving left
        self.assertGreater(rate, 0.5)
        trot.stop()
        self.assertIsNone(trot.motion())


@needs_mujoco
class ViewTests(unittest.TestCase):
    def wait_for_frame(self, view):
        frame = view.next_frame(timeout=10.0)
        self.assertIsNone(view.error)
        self.assertIsNotNone(frame)
        return frame

    def test_renders_frames_of_the_commanded_pose(self):
        pygame.init()
        view = rv.RobotView(BIOMIMETIC, size=(320, 240))
        try:
            first = self.wait_for_frame(view)
            self.assertEqual(first.get_size(), (320, 240))
            rest = pygame.image.tobytes(first, 'RGB')
            view.legs(sg.standing_positions(BIOMIMETIC), 0)
            standing = self.wait_for_frame(view)
            self.assertNotEqual(pygame.image.tobytes(standing, 'RGB'), rest)
            angles, _ = view.pose()
            self.assertEqual(angles, sg.standing_positions(BIOMIMETIC))
        finally:
            view.close()
            pygame.quit()
        self.assertFalse(view._thread.is_alive())

    def test_the_panel_shows_the_model_in_stand_mode_and_follows_commands(self):
        pygame.init()
        window = pygame.Surface((1280, 800))
        panel = ControlPanel(ROOT / 'docs' / 'poses')
        panel.set_design('BIOMIMETIC')
        pose = StandUp(BIOMIMETIC, robot=None)
        try:
            panel.robot_command(sg.standing_positions(BIOMIMETIC), 400)
            self.assertIsNotNone(panel.robot_view)
            self.wait_for_frame(panel.robot_view)
            panel.draw(window, 'TROT', pose)
            self.assertEqual(panel.active_preview, 'MODEL')
            self.assertEqual(panel.robot_view._legs.target, sg.standing_positions(BIOMIMETIC))
            # Q8 legs have no model: back to the gait pictures, view stopped.
            view = panel.robot_view
            panel.set_design('Q8')
            self.assertIsNone(panel.robot_view)
            self.assertFalse(view._thread.is_alive())
        finally:
            panel.close()
            pygame.quit()


    def test_the_view_follows_3d_control(self):
        from test_imu_walk import STAND, link, status
        pygame.init()
        window = pygame.Surface((1280, 800))
        panel = ControlPanel(ROOT / 'docs' / 'poses')
        panel.set_design('BIOMIMETIC')
        robot = link()
        robot.turn_offsets = [0] * 8
        walk = iw.ImuWalk(robot)
        frame = sg.SquroTrot(BIOMIMETIC, profiles=[sg.FAST]).trajectories['TROT_FAST']['f'][5]
        gravity = (0.05, -0.1, -0.99)
        pose = StandUp(BIOMIMETIC, robot=None)
        try:
            panel.robot_command(sg.standing_positions(BIOMIMETIC), 0)
            self.wait_for_frame(panel.robot_view)
            walk.start()
            for i in range(30):
                walk.feed(status(2, gravity=gravity, command=(0.3, 0.0), legs=frame, heading=0.5, robot_ms=i * 20))
            panel.draw(window, 'TROT', pose, imu_walk=walk)
            view = panel.robot_view
            self.assertEqual(panel.active_preview, 'MODEL')
            for got, want in zip(view._legs.target, frame):
                self.assertAlmostEqual(got, want, delta=0.03)
            lean, place, trail = view.body()
            self.assertEqual(lean, gravity)
            self.assertAlmostEqual(place[0], 0.3 * 29 * 0.02)
            self.assertEqual(place[1:], (0.0, 0.0))
            self.assertEqual(trail, walk.track.trail)
            self.wait_for_frame(view)
            # The reply that ends the session: the GUI's own command to stand shows, not the robot's last goals.
            walk.stop()
            walk.feed(status(0, reason=1, legs=frame, heading=0.5, robot_ms=600))
            panel.robot_command(sg.standing_positions(BIOMIMETIC), 500)
            panel.draw(window, 'TROT', pose, imu_walk=walk)
            self.assertEqual(view._legs.target, sg.standing_positions(BIOMIMETIC))
            self.assertIsNone(view.body()[0])
            # Out of 3D control its steps walk it on from there, the Track along.
            time.sleep(0.6)
            self.wait_for_frame(view)
            panel.draw(window, 'TROT', pose, imu_walk=walk)
            self.assertEqual(view.body()[1], (walk.track.x, walk.track.y, walk.track.heading))
            self.assertAlmostEqual(walk.track.x, 0.3 * 29 * 0.02, delta=0.02)
            # A double-click on the view brings the robot back to the middle of the floor.
            click = (PICTURE_SPOT, pygame.MOUSEBUTTONDOWN)
            panel.handle_mouse([pygame.event.Event(click[1], button=1, pos=click[0]) for _ in range(2)])
            panel.draw(window, 'TROT', pose, imu_walk=walk)
            self.assertEqual(view.body()[1:], ((0.0, 0.0, 0.0), [(0.0, 0.0)]))
        finally:
            panel.close()
            pygame.quit()


    def test_out_of_3d_control_its_steps_walk_it_and_the_track_across_the_floor(self):
        ms = [50000]
        clock = lambda: ms[0] / 1000.0
        view = rv.RobotView(BIOMIMETIC, size=(64, 48), clock=clock)
        view.close()                                     # driven by hand here, not by its thread
        self.assertIsNone(view.error)

        class Walk:                                      # an ImuWalk, switched off
            engaged, legs, legs_id, lean = False, None, 0, None
            track = iw.Track()

        walk = Walk()
        trot = sg.SquroTrot(BIOMIMETIC, clock=clock, profiles=[sg.FAST])
        view.legs(trot.home, 0)

        def play(seconds, gait):
            """The GUI's frame thread and the view's frames: a leg command when due, a frame every 30 ms."""
            for _ in range(round(seconds * 1000)):
                step = trot.tick()
                if step:
                    view.legs(*step)
                ms[0] += 1
                if ms[0] % 30 == 0:
                    view.follow_trot(gait)
                    view.follow_walk(walk)
                    view.follow_steps()

        play(0.5, trot)
        self.assertEqual((walk.track.x, walk.track.y, walk.track.heading), (0.0, 0.0, 0.0))
        trot.start_movement('f')
        play(3.0, trot)
        track = walk.track
        self.assertAlmostEqual(track.x, 2.5 * sg.FAST.speed / 1000, delta=0.06)
        self.assertLess(abs(track.y), 0.01)
        self.assertGreater(len(track.trail), 20)
        view.follow_walk(walk)
        self.assertEqual(view.body()[1:], ((track.x, track.y, track.heading), track.trail))
        # In 3D control the robot's replies move it, not its steps.
        walk.engaged = True
        where = (track.x, track.y, track.heading)
        play(1.0, trot)
        self.assertEqual((track.x, track.y, track.heading), where)
        # A springy gait moves as it did on the full model: here 0.2 m/s, turning left at 1 rad/s.
        walk.engaged = False
        recorded = type('Trot', (), {'motion': lambda self: (0.2, 1.0)})()
        play(1.0, recorded)
        self.assertAlmostEqual(track.heading, where[2] + 1.0, delta=0.05)
        self.assertAlmostEqual(math.hypot(track.x - where[0], track.y - where[1]), 0.4 * math.sin(0.5), delta=0.01)


@needs_mujoco
class GuiTests(unittest.TestCase):
    def test_the_view_hears_the_stand_up_and_walking_backward(self):
        import tempfile
        from test_head_and_trot import GuiTests as Harness
        from test_leg_detection import SQURO_WALLS
        from test_startup_gui import FakeLink, key
        from test_stand_up import RESTING
        heard = []
        original = rv.RobotView.legs

        def spy(view, angles, move_ms=0):
            heard.append((list(angles), move_ms))
            return original(view, angles, move_ms)

        link = FakeLink(RESTING, SQURO_WALLS)
        held = lambda name, n: name == 'move' and 700 <= n <= 800
        with tempfile.TemporaryDirectory() as home, patch.dict(os.environ, {'Q8BOT_HOME': home}), \
                patch.object(rv.RobotView, 'legs', spy):
            Harness.run_gui(None, link, 850, held, script={12: key(pygame.K_t)}, direction='b')
        sent = [(c[1], c[2]) for c in link.calls if c[0] == 'move']
        self.assertGreater(len(sent), 30)
        # First the released legs as measured before torque comes on, shown at
        # once; then every leg command, as sent.
        from stand_up import model_angles
        measured, at_once = heard[0]
        self.assertEqual(at_once, 0)
        for a, b in zip(measured, model_angles(BIOMIMETIC, RESTING)):
            self.assertAlmostEqual(a, b, delta=0.1)
        self.assertEqual(heard[1:], sent)
        backward = sg.build_trot(BIOMIMETIC, sg.REVERSE)['b']
        self.assertTrue(any(angles in backward for angles, _ in heard))


class FallbackTests(unittest.TestCase):
    def test_without_mujoco_the_schematic_stays(self):
        pygame.init()
        window = pygame.Surface((1280, 800))
        panel = ControlPanel(ROOT / 'docs' / 'poses')
        panel.set_design('BIOMIMETIC')
        with patch.object(rv, 'available', return_value=False):
            panel.robot_command(sg.standing_positions(BIOMIMETIC), 0)
            panel.draw(window, 'TROT', StandUp(BIOMIMETIC, robot=None))
        self.assertIsNone(panel.robot_view)
        self.assertEqual(panel.active_preview, 'STANDING')
        pygame.quit()

    def test_a_view_that_fails_falls_back_to_the_schematic(self):
        pygame.init()
        window = pygame.Surface((1280, 800))
        panel = ControlPanel(ROOT / 'docs' / 'poses')
        panel.set_design('BIOMIMETIC')

        class Broken:
            design, error = BIOMIMETIC, 'RuntimeError: no GL'

            def close(self):
                pass

        panel.robot_view = Broken()
        panel.draw(window, 'TROT', StandUp(BIOMIMETIC, robot=None))
        self.assertEqual(panel.active_preview, 'STANDING')
        pygame.quit()


if __name__ == '__main__':
    unittest.main()
