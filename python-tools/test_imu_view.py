"""The IMU stream: its reply on the wire, the angle conventions, and the window."""
import os
os.environ.setdefault('SDL_VIDEODRIVER', 'dummy')
os.environ.setdefault('SDL_AUDIODRIVER', 'dummy')
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'ratbot'))
sys.path.insert(0, str(ROOT))
import pygame
import espnow
import imu_view as iv
import robot_view as rv
from leg_designs import BIOMIMETIC

needs_mujoco = unittest.skipUnless(rv.available(), 'mujoco or the model files are not installed')


def wire(quat=iv.IDENTITY, gyro=(0, 0, 0), accel=(0, 0, 9.81), flags=3, sequence=0,
         accuracy=3, age_ms=4, robot_ms=123456):
    """The line the controller prints for one TAG_IMU reply, as numbers,
    encoded as ImuLink::encode does."""
    def offset(v, scale):
        return max(0, min(65535, round(v * scale) + 32768))
    values = [espnow.TAG_IMU, flags, sequence]
    values += [offset(q, espnow.IMU_QUAT_SCALE) for q in quat]
    values += [offset(g, espnow.IMU_GYRO_SCALE) for g in gyro]
    values += [offset(a, espnow.IMU_ACCEL_SCALE) for a in accel]
    values += [accuracy, age_ms, robot_ms & 0xFFFF, robot_ms >> 16]
    return values + [0] * (100 - len(values))


def turned(roll=0.0, pitch=0.0, yaw=0.0):
    """World from body for these Z-Y-X angles."""
    return iv.quat_multiply(iv.about('z', yaw), iv.quat_multiply(iv.about('y', pitch), iv.about('x', roll)))


class FakeSerial:
    def __init__(self):
        self.written = []

    def write(self, data):
        self.written.append(data)


class ReplyTests(unittest.TestCase):
    def test_reply_decodes_as_the_firmware_encodes_it(self):
        half = math.sqrt(0.5)
        line = ' '.join(str(v) for v in wire((half, 0, 0, -half), (1.234, -0.5, 0), (0.1, -0.2, 9.81),
                                             sequence=42, robot_ms=70015)) + ' \r\n'
        reply = espnow.decode_reply(espnow.parse_values(line.encode()))
        self.assertEqual(reply['kind'], 'imu')
        self.assertTrue(reply['found'] and reply['fresh'])
        self.assertEqual(reply['sequence'], 42)
        for got, want in zip(reply['quat'], (half, 0, 0, -half)):
            self.assertAlmostEqual(got, want, places=4)
        self.assertAlmostEqual(reply['gyro'][0], 1.234, places=3)
        self.assertAlmostEqual(reply['gyro'][1], -0.5, places=3)
        self.assertAlmostEqual(reply['accel'][2], 9.81, places=2)
        self.assertEqual((reply['accuracy'], reply['age_ms'], reply['robot_ms']), (3, 4, 70015))

    def test_status_flags(self):
        reply = espnow.decode_reply(wire(flags=1))
        self.assertTrue(reply['found'])
        self.assertFalse(reply['fresh'])
        self.assertFalse(espnow.decode_reply(wire(flags=0))['found'])

    def test_a_cut_line_is_not_a_reply(self):
        self.assertIsNone(espnow.decode_reply(wire()[:10]))

    def test_stream_command(self):
        q8 = espnow.q8_espnow.__new__(espnow.q8_espnow)
        q8.serialHandler, q8.torque_on = FakeSerial(), False
        q8.stream_imu(50)
        q8.stream_imu(0)
        self.assertEqual(q8.serialHandler.written,
                         [b'50,0,0,0,0,0,0,0,13,0,0;', b'0,0,0,0,0,0,0,0,13,0,0;'])
        self.assertLessEqual(len(q8.serialHandler.written[0]) - 1, espnow.MAX_COMMAND_CHARS)


class AngleTests(unittest.TestCase):
    def assertAngles(self, quat, roll, pitch, yaw):
        got = iv.roll_pitch_yaw(quat)
        for g, w in zip(got, (roll, pitch, yaw)):
            self.assertAlmostEqual(g, w, places=6)

    def test_roll_pitch_yaw_round_trip(self):
        self.assertAngles(turned(30, 20, 60), 30, 20, 60)
        self.assertAngles(turned(-170, -45, 179), -170, -45, 179)

    def test_signs_match_the_model_view(self):
        # Pitch + lowers the nose (robot_view's body_pose uses the same sense).
        nose = iv.rotate(turned(pitch=20), (1, 0, 0))
        self.assertLess(nose[2], 0)
        # Roll + lowers the right side (-y).
        right = iv.rotate(turned(roll=20), (0, -1, 0))
        self.assertLess(right[2], 0)
        # Yaw + turns the nose left (+y).
        self.assertGreater(iv.rotate(turned(yaw=20), (1, 0, 0))[1], 0)

    def test_heading_starts_at_zero(self):
        attitude = iv.Attitude()
        self.assertAngles(attitude.body(turned(5, -3, 70)), 5, -3, 0)
        self.assertAngles(attitude.body(turned(5, -3, 100)), 5, -3, 30)

    def test_sensor_turned_on_its_mounting(self):
        # Sensor x points left of the nose: the robot pitching must still read pitch.
        mount = iv.mount_rotation(90)
        sensor = iv.quat_multiply(turned(pitch=20), mount)
        attitude = iv.Attitude(mount)
        self.assertAngles(attitude.body(sensor), 0, 20, 0)
        # The same reading taken as if the sensor were straight reads roll instead.
        self.assertAngles(iv.Attitude().body(sensor), 20, 0, 0)

    def test_sensor_upside_down(self):
        mount = iv.mount_rotation(0, flip=True)
        attitude = iv.Attitude(mount)
        self.assertAngles(attitude.body(iv.quat_multiply(turned(roll=15, pitch=-10), mount)), 15, -10, 0)
        # Gravity, which the sensor sees on its own -z, is down for the robot.
        accel = attitude.vector((0, 0, -9.81))
        self.assertAlmostEqual(accel[2], 9.81, places=6)

    def test_level_takes_out_a_tilted_mounting(self):
        tilt = iv.quat_multiply(iv.about('x', 4), iv.about('y', -3))   # sensor not quite flat
        attitude = iv.Attitude()
        reading = lambda body: iv.quat_multiply(body, tilt)
        attitude.body(reading(turned(yaw=40)))
        self.assertTrue(attitude.take_level())
        self.assertAngles(attitude.body(reading(turned(yaw=40))), 0, 0, 0)
        roll, pitch, _ = iv.roll_pitch_yaw(attitude.body(reading(turned(pitch=25, yaw=40))))
        self.assertAlmostEqual(pitch, 25, delta=0.5)
        self.assertAlmostEqual(roll, 0, delta=0.5)
        attitude.clear_level()
        self.assertFalse(attitude.levelled)

    def test_level_needs_a_reading(self):
        self.assertFalse(iv.Attitude().take_level())


class StreamTests(unittest.TestCase):
    def reply(self, sequence, fresh=True, quat=iv.IDENTITY):
        return espnow.decode_reply(wire(quat, sequence=sequence, flags=3 if fresh else 1))

    def test_counts_lost_readings_across_the_wrap(self):
        stream = iv.ImuStream(iv.Attitude())
        for t, sequence in enumerate((65533, 65534, 1, 2, 5)):
            stream.add(self.reply(sequence), t * 0.02)
        self.assertEqual(stream.dropped, 2 + 2)  # 65535 and 0, then 3 and 4
        stream.add(self.reply(30000), 0.2)      # the robot restarted
        self.assertEqual(stream.dropped, 4)

    def test_keeps_ten_seconds(self):
        stream = iv.ImuStream(iv.Attitude())
        for i in range(600):
            stream.add(self.reply(i), i * 0.02)
        self.assertLessEqual(stream.history[-1][0] - stream.history[0][0], iv.HISTORY_S)
        self.assertAlmostEqual(stream.rate(), 50, delta=1)

    def test_stale_readings_move_nothing(self):
        stream = iv.ImuStream(iv.Attitude())
        stream.add(self.reply(0, fresh=False, quat=turned(pitch=30)), 0.0)
        self.assertIsNone(stream.body)
        self.assertEqual(len(stream.history), 0)
        self.assertIn('no readings', stream.status(0.1, 0.0))

    def test_status_lines(self):
        stream = iv.ImuStream(iv.Attitude())
        self.assertIn('Asking', stream.status(1.0, 0.0))
        self.assertIn('No IMU replies', stream.status(5.0, 0.0))
        stream.add(espnow.decode_reply(wire(flags=0)), 5.0)
        self.assertIn('no BNO085', stream.status(5.1, 0.0))
        self.assertIn('stopped', stream.status(9.0, 0.0))

    def test_roll_pitch_scale_grows_with_the_motion(self):
        self.assertEqual(iv.roll_pitch_scale([(0, 4, -8, 0)], 1), 10)
        self.assertEqual(iv.roll_pitch_scale([(0, 4, -8, 0), (1, -25, 0, 0)], 1), 30)
        self.assertEqual(iv.roll_pitch_scale([], 2), 10)


class WindowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        pygame.init()
        cls.window = pygame.display.set_mode(iv.WINDOW_SIZE)

    def fed(self):
        stream = iv.ImuStream(iv.Attitude())
        for i in range(500):
            t = i * 0.02
            quat = turned(20 * math.sin(t), 8 * math.cos(2 * t), (40 * t) % 360 - 180)
            stream.add(espnow.decode_reply(wire(quat, gyro=(0.1, 0.2, 0.7), sequence=i)), t)
        return stream, 500 * 0.02

    def test_draws_without_the_model(self):
        stream, now = self.fed()
        iv.ImuWindow(stream, None, 'mount').render(self.window, now, 0.0)
        iv.ImuWindow(iv.ImuStream(iv.Attitude()), None, 'mount').render(self.window, 1.0, 0.0)

    @needs_mujoco
    def test_draws_the_turned_model(self):
        stream, now = self.fed()
        view = rv.RobotView(BIOMIMETIC, size=iv.VIEW_RECT[2:])
        try:
            view.attitude(turned(roll=30, pitch=-20))
            self.assertIsNotNone(view.next_frame())
            self.assertIsNone(view.error)
            iv.ImuWindow(stream, view, 'mount').render(self.window, now, 0.0)
        finally:
            view.close()


class StreamingLink:
    """FakeLink (test_startup_gui) that also answers the IMU stream request."""

    @staticmethod
    def make(pitch=20.0):
        from test_leg_detection import SQURO_WALLS
        from test_startup_gui import FakeLink
        from test_stand_up import RESTING

        class Link(FakeLink):
            sequence = 0

            def stream_imu(self, hz):
                self.calls.append(('imu', hz))
                for _ in range(5 if hz else 0):
                    line = ' '.join(str(v) for v in wire(turned(pitch=pitch), sequence=self.sequence))
                    self.pending.append((line + ' \r\n').encode())
                    self.sequence += 1
        return Link(RESTING, SQURO_WALLS)


class ControlGuiTests(unittest.TestCase):
    def test_i_is_the_imu_key_and_no_key_does_two_things(self):
        from control_config import KEYBOARD_MAPPING
        self.assertEqual(KEYBOARD_MAPPING['actions']['imu'], pygame.K_i)
        keys = list(KEYBOARD_MAPPING['actions'].values()) + list(KEYBOARD_MAPPING['movement'].values())
        self.assertEqual(len(keys), len(set(keys)))

    def test_the_read_out_line_says_what_it_has(self):
        from control_panel import ControlPanel
        pygame.init()
        window = pygame.display.set_mode(iv.WINDOW_SIZE)
        panel = ControlPanel(ROOT / 'docs' / 'poses', model_view=False)
        try:
            panel._imu_line(window, None)                  # off: nothing drawn
            stream = iv.ImuStream(iv.Attitude(), started=0.0)
            panel.show_imu(stream)
            panel._imu_line(window, None)                  # waiting for readings
            stream.add(espnow.decode_reply(wire(turned(pitch=10))), time_now())
            self.assertTrue(stream.live(time_now()))
            panel._imu_line(window, None)
            panel.show_imu(None)
            self.assertIsNone(panel.imu)
        finally:
            panel.close()

    @needs_mujoco
    def test_i_streams_the_imu_into_the_gui_and_stops_it(self):
        import tempfile
        from unittest.mock import patch
        from control_panel import ControlPanel
        from test_head_and_trot import GuiTests as Harness
        from test_startup_gui import key
        seen = []
        original = ControlPanel.show_imu

        def spy(panel, stream):
            seen.append(None if stream is None else stream.angles)
            return original(panel, stream)

        link = StreamingLink.make(pitch=20.0)
        with tempfile.TemporaryDirectory() as home, patch.dict(os.environ, {'Q8BOT_HOME': home}), \
                patch.object(ControlPanel, 'show_imu', spy):
            Harness.run_gui(None, link, 300, lambda name, n: False,
                            script={20: key(pygame.K_i), 250: key(pygame.K_i)})
        streams = [c for c in link.calls if c[0] == 'imu']
        self.assertEqual(streams[0], ('imu', 25))
        self.assertEqual(streams[-1], ('imu', 0))
        readings = [angles for angles in seen if angles is not None]
        self.assertTrue(readings, 'the panel never got a reading')
        self.assertAlmostEqual(readings[-1][1], 20.0, places=2)   # pitch, nose down
        self.assertIsNone(seen[-1])                               # off again at the end
        # Nothing else was sent because of the IMU: no torque before T.
        self.assertNotIn('arm', link.kinds())


def time_now():
    import time
    return time.monotonic()


@needs_mujoco
class FloatingModelTests(unittest.TestCase):
    def test_a_turned_body_stays_above_the_floor(self):
        import mujoco
        model = rv.load_model((320, 240))
        rig = rv.Rig(model, BIOMIMETIC)
        data = mujoco.MjData(model)
        angles = rv.RobotView.rest_pose(BIOMIMETIC)
        floor = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, 'floor')
        for quat in (turned(), turned(roll=180), turned(pitch=89), turned(pitch=-89, yaw=50)):
            data.qpos[:] = rig.qpos(angles, 0.0, quat)
            mujoco.mj_kinematics(model, data)
            data.qpos[rig.base + 2] = rig.reach(data) + rv.FLOAT_GAP
            mujoco.mj_kinematics(model, data)
            mujoco.mj_collision(model, data)
            touching = [c for c in data.contact[:data.ncon] if floor in (c.geom1, c.geom2)]
            self.assertEqual(touching, [])
            self.assertTrue(all(z > 0 for z in data.geom_xpos[model.geom_bodyid != 0][:, 2]))


if __name__ == '__main__':
    unittest.main()
