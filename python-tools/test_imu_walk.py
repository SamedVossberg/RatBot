"""3D control (I): the stick packets, the robot's status replies, and the GUI side's session (imu_walk.py).

The controller itself runs on the robot; firmware/ratbot_robot/test_host/test_joystick.cpp checks it against the
simulator's golden traces."""
import os
os.environ.setdefault('SDL_VIDEODRIVER', 'dummy')
os.environ.setdefault('SDL_AUDIODRIVER', 'dummy')
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'ratbot'))
import pygame
import espnow
import imu_walk as iw
from control_config import JOYSTICK_CONFIG, KEYBOARD_MAPPING


def link():
    robot = espnow.q8_espnow.__new__(espnow.q8_espnow)
    robot.sent = []
    robot.serialHandler = type('Port', (), {'write': lambda self, data: robot.sent.append(data.decode())})()
    robot.torque_on = True
    return robot


def status(state, reason=0, gravity=(0.0, 0.0, -1.0), tilt=(0.0, 0.0), uptime=0, reset=1, imu=(0, 0, 0, 0, 0)):
    """A TAG_JOY reply line as the controller dongle prints it. uptime 0: firmware before the robot's diagnostics."""
    d = [0] * 100
    d[0], d[1], d[2], d[3] = espnow.TAG_JOY, state, reason, 3
    d[4:7] = [32768 + 10, 32768 - 20, 32768]
    d[7:10] = [32768 + round(g * 10000) for g in gravity]
    d[10:12] = [32768 + 300, 32768 - 500]
    d[12:19] = [420, 1800, 2, 17, 4, 1, 0x4A]
    d[20:26] = [32768 + round(v * 100) for v in (*tilt, -0.5, 1.25, 0.75, -0.25)]
    if uptime:
        d[26:33] = [reset, uptime, *imu]
    return espnow.decode_reply(espnow.parse_values(' '.join(map(str, d))))


class LinkTests(unittest.TestCase):
    def test_stick_packet(self):
        robot = link()
        robot.send_stick(-0.25, 1.7, 65537, 1)
        robot.send_stick(-1, -1, 65535, 3, -1.0, -3.0)           # the right stick, in fields 5 and 6
        self.assertEqual(robot.sent, ['-0.250,1.000,1,1,0.000,0.000,0,0,13,0,1;',
                                      '-1.000,-1.000,65535,3,-1.000,-1.000,0,0,13,0,1;'])
        self.assertLessEqual(max(len(p) for p in robot.sent) - 1, espnow.MAX_COMMAND_CHARS)

    def test_status_reply(self):
        r = status(2, gravity=(0.1, 0.0, -0.99))
        self.assertEqual((r['kind'], r['state'], r['reason'], r['imu_found'], r['imu_fresh']),
                         ('imu_walk', 2, 0, True, True))
        self.assertEqual(r['gyro'], (0.01, -0.02, 0.0))
        self.assertEqual(r['gravity'], (0.1, 0.0, -0.99))
        self.assertEqual(r['command'], (0.3, -0.5))
        self.assertEqual((r['infer_us'], r['worst_us'], r['late'], r['seq'], r['imu_age_ms']), (420, 1800, 2, 17, 4))
        self.assertTrue(r['needs_neutral'])
        self.assertEqual(r['imu_address'], 0x4A)
        r = status(4, tilt=(12.34, -5.0))
        self.assertEqual((r['tilt'], r['tilt_measured'], r['tilt_trim']), ((12.34, -5.0), (-0.5, 1.25), (0.75, -0.25)))
        r = status(0, uptime=532, reset=9, imu=(3, 420, 2, 1, 4))
        self.assertEqual((r['reset_reason'], r['uptime_s'], r['imu_dropouts'], r['imu_longest_gap_ms'],
                          r['imu_reenables'], r['imu_resets_asked'], r['imu_resets']), (9, 532, 3, 420, 2, 1, 4))


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.clock = [0.0]
        self.robot = link()
        self.walk = iw.ImuWalk(self.robot, clock=lambda: self.clock[0])

    def run_for(self, seconds, dt=0.005):
        for _ in range(round(seconds / dt)):
            self.walk.tick()
            self.clock[0] += dt

    def modes(self):
        return [int(p.split(',')[3]) for p in self.robot.sent]

    def test_start_streams_the_stick_at_50_hz_after_a_stop_packet(self):
        self.walk.start()
        self.walk.stick = (0.5, -0.2)
        self.run_for(0.2)
        self.assertEqual(self.modes()[0], 0)                       # arms the robot
        self.assertTrue(all(m == 1 for m in self.modes()[1:]))
        self.assertIn(len(self.robot.sent) - 1, (9, 10))            # 50 Hz, after the stop packet's 20 ms
        self.assertTrue(self.robot.sent[-1].startswith('0.500,-0.200,'))
        seqs = [int(p.split(',')[2]) for p in self.robot.sent]
        self.assertEqual(seqs, sorted(seqs))

    def test_stop_hands_back_once_the_robot_reports_off(self):
        self.walk.start()
        self.run_for(0.1)
        self.assertIsNone(self.walk.feed(status(1)))
        self.assertIsNone(self.walk.feed(status(2)))
        self.walk.stop()
        self.run_for(0.1)
        self.assertEqual(self.modes()[-1], 0)
        self.assertTrue(self.walk.engaged)                          # still sending until the robot stopped
        self.assertIsNone(self.walk.feed(status(3, reason=1)))
        self.assertEqual(self.walk.feed(status(0, reason=1)), 'stopped')
        self.assertFalse(self.walk.engaged)
        count = len(self.robot.sent)
        self.run_for(0.1)
        self.assertEqual(len(self.robot.sent), count)               # nothing more goes out

    def test_a_fall_is_reported_and_not_handed_back(self):
        self.walk.start()
        self.walk.feed(status(2))
        self.assertEqual(self.walk.feed(status(0, reason=iw.FELL)), 'fell')
        self.assertFalse(self.walk.engaged)
        self.assertIn('tipped over', self.walk.messages[-1][1])

    def test_a_refused_start_says_why(self):
        self.walk.start()
        self.run_for(0.05)
        self.assertIsNone(self.walk.feed(status(0, reason=8)))
        self.assertFalse(self.walk.engaged)
        self.assertEqual(self.walk.messages[-1], ('error', '3D control did not start: the robot is not upright.'))

    def test_old_firmware_gives_up_after_a_second(self):
        self.walk.start()
        self.run_for(1.1)
        self.assertFalse(self.walk.engaged)
        self.assertEqual(self.modes()[-1], 0)
        self.assertIn('did not answer', self.walk.messages[-1][1])

    def test_a_robot_restart_is_reported(self):
        self.walk.feed(status(0, uptime=600))
        self.walk.feed(status(0, uptime=601))
        self.assertEqual(self.walk.messages, [])
        self.walk.feed(status(0, uptime=12, reset=iw.BROWNOUT))
        self.assertEqual(self.walk.messages[-1],
                         ('warning', 'The robot restarted 12 s ago (brownout: the supply sagged, charge the battery).'))

    def test_old_firmware_reports_no_restart(self):
        self.walk.feed(status(0, uptime=600))
        self.walk.feed(status(0))
        self.walk.feed(status(0, uptime=601))
        self.assertEqual(self.walk.messages, [])

    def test_the_imu_check_reports_the_robot_and_imu_history(self):
        self.walk.check_imu()
        self.walk.feed(status(0, uptime=532, reset=1, imu=(3, 420, 2, 1, 1)))
        self.assertIn('gravity', self.walk.messages[0][1])
        self.assertEqual(self.walk.messages[1][1], 'Robot up 532 s, last start: power-on. IMU since then: 3 dropouts '
                                                   '(longest 420 ms), reports enabled again 2x, BNO085 reset 1x by the '
                                                   'robot, 1 BNO085 resets in all.')
        self.walk.check_imu()
        self.walk.feed(status(0))                                   # firmware before the diagnostics
        self.assertEqual(len(self.walk.messages), 3)

    def test_a_quiet_imu_stop_says_for_how_long(self):
        self.walk.start(tilt=True)
        self.walk.feed(status(4))
        self.walk.feed(status(0, reason=iw.IMU_STALE))
        self.assertEqual(self.walk.messages[-1], ('warning', 'Tilting stopped: the IMU stopped reporting (none for 4 ms). '
                                                             'I while lying down checks the IMU.'))

    def test_walking_sends_the_right_stick_too(self):
        self.walk.start()
        self.walk.stick, self.walk.tilt = (0.1, 0.0), (0.4, -0.6)
        self.run_for(0.05)
        self.assertTrue(self.robot.sent[-1].startswith('0.100,0.000,'))
        self.assertIn(',1,0.400,-0.600,0,0,13,', self.robot.sent[-1])

    def test_tilting_from_standing(self):
        """A tilt session: mode 3 with the right stick only, quiet while it goes well, 'stopped' when the robot has
        put the legs back in the standing pose."""
        self.walk.start(tilt=True)
        self.walk.stick, self.walk.tilt = (0.9, 0.9), (1.0, 0.25)
        self.run_for(0.1)
        self.assertEqual(self.modes()[0], 0)
        self.assertTrue(all(m == 3 for m in self.modes()[1:]))
        self.assertTrue(self.robot.sent[-1].startswith('0.000,0.000,'))   # the left stick does not walk
        self.assertIn(',3,1.000,0.250,', self.robot.sent[-1])
        self.assertIsNone(self.walk.feed(status(4, tilt=(15.0, 2.0))))
        self.assertEqual(self.walk.state, 'tilting')
        self.walk.stop()
        self.run_for(0.05)
        self.assertEqual(self.modes()[-1], 0)
        self.assertEqual(self.walk.feed(status(0, reason=1)), 'stopped')
        self.assertEqual(self.walk.messages, [])
        self.walk.start(tilt=True)
        self.run_for(0.05)
        self.walk.feed(status(0, reason=11))
        self.assertEqual(self.walk.messages[-1],
                         ('error', 'Tilting did not start: the legs are not in the standing pose.'))
        self.walk.start(tilt=True)
        self.run_for(1.1)
        self.assertIn('with body tilt', self.walk.messages[-1][1])

    def test_imu_check_reads_without_moving(self):
        self.walk.check_imu()
        self.assertEqual(self.modes(), [2])
        self.assertFalse(self.walk.engaged)
        self.walk.feed(status(0, gravity=(0.0, 0.0, -1.0)))
        self.assertEqual(self.walk.messages[-1][1], 'IMU (BNO085 at 0x4A): gravity +0.00 +0.00 -1.00, '
                                                    'gyro +0.01 -0.02 +0.00 rad/s')


class KeyTests(unittest.TestCase):
    def test_i_and_the_xbox_right_bumper_are_free(self):
        keys = list(KEYBOARD_MAPPING['actions'].values()) + list(KEYBOARD_MAPPING['movement'].values())
        self.assertEqual(keys.count(pygame.K_i), 1)
        xbox = JOYSTICK_CONFIG['controllers']['Xbox Series X Controller']['buttons']
        self.assertEqual(len(set(xbox.values())), len(xbox))
        self.assertEqual(xbox[JOYSTICK_CONFIG['per_leg_action_mapping']['imu_walk']], 'rightshoulder')


if __name__ == '__main__':
    unittest.main()
