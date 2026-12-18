"""3D control (I): the stick packets, the robot's status replies, and the GUI side's session (imu_walk.py).

The controller itself runs on the robot; firmware/ratbot_robot/test_host/test_joystick.cpp checks it against the
simulator's golden traces."""
import os
os.environ.setdefault('SDL_VIDEODRIVER', 'dummy')
os.environ.setdefault('SDL_AUDIODRIVER', 'dummy')
import math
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


def status(state, reason=0, gravity=(0.0, 0.0, -1.0), tilt=(0.0, 0.0), uptime=None, reset=1, imu=(0, 0, 0, 0, 0),
           command=(0.3, -0.5), legs=None, heading=0.0, robot_ms=0, hold=None):
    """A TAG_JOY reply line as the controller dongle prints it. uptime None: firmware before the robot's diagnostics;
    legs None: firmware before the 3D view's fields (legs in wire degrees, heading in rad)."""
    d = [0] * 100
    d[0], d[1], d[2], d[3] = espnow.TAG_JOY, state, reason, 3
    d[4:7] = [32768 + 10, 32768 - 20, 32768]
    d[7:10] = [32768 + round(g * 10000) for g in gravity]
    d[10:12] = [32768 + round(c * 1000) for c in command]
    d[12:19] = [420, 1800, 2, 17, 4, 1, 0x4A]
    d[20:26] = [32768 + round(v * 100) for v in (*tilt, -0.5, 1.25, 0.75, -0.25)]
    if uptime is not None:
        d[26:33] = [reset, uptime, *imu]
    if legs is not None:
        d[33] = 1
        d[34:42] = [32768 + round(deg * 20) for deg in legs]
        d[42], d[43] = 32768 + round(heading * 10000), robot_ms % 65536
    if hold is not None:   # heading error, deg
        d[46:48] = [1, 32768 + round(hold * 100)]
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
        self.assertEqual((r['legs'], r['heading'], r['robot_ms']), (None, None, None))   # firmware before the 3D view's
        legs = (51.9, 106.95, 411.9, -253.0, -42.65, 76.4, -402.6, 436.4)                 # whole turns included
        r = status(2, legs=legs, heading=-3.1416, robot_ms=65530)
        self.assertEqual(r['legs'], legs)
        self.assertEqual((r['heading'], r['robot_ms']), (-3.1416, 65530))
        self.assertFalse(r['heading_hold'])
        r = status(2, hold=-3.5)
        self.assertEqual((r['heading_hold'], r['heading_error']), (True, -3.5))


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

    def test_a_restart_mid_walk_is_reported_from_its_first_second(self):
        # 2026-12-15: the supply cut out going from a lean to walking. The robot answered the next stick packet in its
        # first second (uptime 0) with torque off; the log said only "torque is off" and hid the restart.
        self.walk.switch_on()
        self.walk.feed(status(2, uptime=109))
        self.walk.feed(status(0, reason=10, uptime=0, reset=iw.POWER_ON))
        self.assertEqual(self.walk.messages[-2:], [
            ('warning', 'The robot restarted just now (power-on: its supply cut out while it moved, charge the '
                        'battery).'),
            ('warning', '3D control stays on: standing the robot up again, it restarted.')])
        self.assertEqual(self.walk.resume(standing=True, busy=False), 'stand')

    def test_a_power_on_between_sessions_is_the_switch(self):
        self.walk.feed(status(0, uptime=600))
        self.walk.feed(status(0, uptime=109, reset=iw.POWER_ON))
        self.assertEqual(self.walk.messages[-1], ('warning', 'The robot restarted 109 s ago (power-on).'))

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


STAND = (51.919, 106.98, 51.919, 106.98, -42.63, 76.426, -42.63, 76.426)


class SwitchedOnTests(unittest.TestCase):
    """I switches 3D control on, and it stays on whatever stops the robot: resume() says what the GUI does next."""
    def setUp(self):
        self.clock = [0.0]
        self.robot = link()
        self.walk = iw.ImuWalk(self.robot, clock=lambda: self.clock[0])

    def later(self, seconds):
        self.clock[0] += seconds

    def notes(self):
        return [text for level, text in self.walk.messages if text.startswith('3D control stays on')]

    def test_a_missing_imu_is_tried_again_every_second(self):
        self.walk.switch_on()
        for _ in range(3):                                   # the robot looks for its BNO085 meanwhile
            self.assertIsNone(self.walk.feed(status(0, reason=6)))
            self.assertTrue(self.walk.on)
            self.assertFalse(self.walk.engaged)
            self.assertIsNone(self.walk.resume(standing=True, busy=False))      # not yet
            self.later(iw.RETRY_S)
            self.assertIsNone(self.walk.resume(standing=False, busy=False))     # not while it does not stand
            self.assertIsNone(self.walk.resume(standing=True, busy=True))       # nor during a motion
            self.assertEqual(self.walk.resume(standing=True, busy=False), 'start')
            self.assertTrue(self.walk.wanted)
        self.assertEqual(self.notes(), ['3D control stays on: no BNO085 IMU answers on the robot, trying again '
                                        'every 1 s while it stands.'])                  # said once
        self.walk.feed(status(1))
        self.assertEqual(self.walk.state, 'easing')

    def test_a_stall_or_lost_stick_hands_back_and_walks_on(self):
        self.walk.switch_on()
        self.walk.feed(status(2))
        self.assertEqual(self.walk.feed(status(0, reason=iw.IMU_STALE)), 'stopped')      # the GUI eases to standing
        self.assertTrue(self.walk.on)
        self.later(iw.RETRY_S)
        self.assertEqual(self.walk.resume(standing=True, busy=False), 'start')

    def test_a_fall_releases_torque_and_walks_on_once_stood_up(self):
        """No get-up by itself: the GUI releases torque ('fell'); once T or F has stood the robot up it walks on."""
        self.walk.switch_on()
        self.walk.feed(status(2))
        self.assertEqual(self.walk.feed(status(0, reason=iw.FELL)), 'fell')
        self.assertTrue(self.walk.on)
        self.assertIsNone(self.walk.need)
        self.assertIn('torque released', self.notes()[-1])
        for _ in range(5):                                  # lying, released: it waits, whatever the time
            self.later(iw.RETRY_S)
            self.assertIsNone(self.walk.resume(standing=False, busy=False))
        self.assertIsNone(self.walk.resume(standing=False, busy=True))         # T standing it up
        self.assertEqual(self.walk.resume(standing=True, busy=False), 'start')
        self.walk.feed(status(0, reason=8))                 # stood up, but not upright: tries again, no motion
        self.assertIsNone(self.walk.need)
        self.later(iw.RETRY_S)
        self.assertEqual(self.walk.resume(standing=True, busy=False), 'start')
        self.assertIsNone(self.walk.feed(status(1)))

    def test_torque_off_or_a_restart_stands_it_up_again(self):
        self.walk.switch_on()
        self.walk.feed(status(2, uptime=300))
        self.assertIsNone(self.walk.feed(status(0, reason=10, uptime=3)))       # restarted, torque off: no ease
        self.assertEqual(self.walk.resume(standing=True, busy=False), 'stand')
        self.assertIsNone(self.walk.resume(standing=False, busy=True))
        self.assertEqual(self.walk.resume(standing=True, busy=False), 'start')
        self.walk.feed(status(0, reason=7, uptime=4))                           # no pose: stand up again
        self.assertEqual(self.walk.need, 'stand')

    def test_no_answer_keeps_it_on(self):
        self.walk.switch_on()
        for _ in range(round((iw.ANSWER_S + 0.1) / 0.005)):
            self.walk.tick()
            self.later(0.005)
        self.assertTrue(self.walk.on)
        self.assertFalse(self.walk.engaged)
        self.assertIn('does not answer', self.notes()[-1])

    def test_switching_off_stops_it_and_ends_the_waiting(self):
        self.walk.switch_on()
        self.walk.feed(status(2))
        self.walk.switch_off()
        self.assertFalse(self.walk.wanted)
        self.assertEqual(self.walk.feed(status(0, reason=1)), 'stopped')
        self.assertEqual(self.walk.messages[-1], ('info', '3D control stopped.'))
        self.later(10.0)
        self.assertIsNone(self.walk.resume(standing=True, busy=False))
        self.walk.switch_on()
        self.walk.feed(status(0, reason=6))
        self.walk.switch_off()
        self.later(10.0)
        self.assertIsNone(self.walk.resume(standing=True, busy=False))

    def test_a_tilt_session_is_not_switched_on(self):
        self.walk.start(tilt=True)
        self.walk.feed(status(4))
        self.assertEqual(self.walk.feed(status(0, reason=iw.FELL)), 'fell')
        self.assertFalse(self.walk.on)

    def test_firmware_without_the_legs_is_named_once(self):
        self.walk.switch_on()
        self.walk.feed(status(1))
        self.walk.feed(status(2))
        warnings = [text for level, text in self.walk.messages if 'does not report its legs' in text]
        self.assertEqual(len(warnings), 1)
        self.walk.feed(status(0, reason=3))
        self.later(iw.RETRY_S)
        self.walk.resume(standing=True, busy=False)
        self.walk.feed(status(1))
        self.assertEqual(len([t for _, t in self.walk.messages if 'does not report its legs' in t]), 1)
        walk = iw.ImuWalk(link())
        walk.switch_on()
        walk.feed(status(1, legs=STAND))
        self.assertFalse(any('does not report' in t for _, t in walk.messages))


class ViewTests(unittest.TestCase):
    """What 3D control gives the GUI's 3D view: the legs the robot drives, its lean, and where it walked (Track)."""
    def setUp(self):
        self.clock = [0.0]
        self.robot = link()
        self.walk = iw.ImuWalk(self.robot, clock=lambda: self.clock[0])

    def walk_for(self, seconds, command, turn=0.0, heading=3.0, state=2, start_ms=65000):
        """Replies every 20 ms from the robot, turning at ``turn`` rad/s by its IMU heading; the last heading."""
        for i in range(round(seconds / 0.02) + 1):
            imu = iw.wrap(heading + turn * i * 0.02)
            self.walk.feed(status(state, command=command, legs=STAND, heading=imu, robot_ms=start_ms + i * 20))
        return imu

    def test_the_legs_the_robot_drives_reach_the_view_in_model_terms(self):
        self.robot.turn_offsets = [1, 0, 0, 0, 0, 0, 0, -1]
        wire = [deg + 360 * turns for deg, turns in zip(STAND, self.robot.turn_offsets)]
        self.walk.check_imu()
        self.walk.feed(status(0, legs=wire))                       # an IMU check: no session
        self.walk.start()
        self.walk.feed(status(0, reason=8, legs=wire))             # refused
        self.assertEqual((self.walk.legs, self.walk.legs_id, self.walk.lean), (None, 0, None))
        self.walk.start()
        self.walk.feed(status(1, gravity=(0.1, 0.0, -0.99), legs=wire))
        for got, want in zip(self.walk.legs, STAND):
            self.assertAlmostEqual(got, want, delta=0.03)
        self.assertEqual((self.walk.legs_id, self.walk.lean), (1, (0.1, 0.0, -0.99)))
        self.walk.stop()
        self.assertEqual(self.walk.feed(status(0, reason=1, legs=wire)), 'stopped')
        self.assertEqual((self.walk.legs_id, self.walk.lean), (2, None))
        self.walk.feed(status(0, legs=wire))                       # nothing more after the session
        self.assertEqual(self.walk.legs_id, 2)

    def test_the_track_walks_the_commanded_speed_along_the_imu_heading(self):
        track = self.walk.track
        self.walk.start()
        # A quarter turn left in 1 s at 0.2 m/s. The IMU heading starts wherever the BNO085 started and wraps past
        # pi; the robot's clock wraps past 65535 ms.
        last = self.walk_for(1.0, (0.2, 0.0), turn=math.pi / 2)
        radius = 0.2 / (math.pi / 2)
        self.assertAlmostEqual(track.heading, math.pi / 2, delta=1e-3)
        self.assertAlmostEqual(track.x, radius, delta=1e-3)
        self.assertAlmostEqual(track.y, radius, delta=1e-3)
        self.assertGreater(len(track.trail), 15)
        for (x0, y0), (x1, y1) in zip(track.trail, track.trail[1:]):
            self.assertGreaterEqual(math.hypot(x1 - x0, y1 - y0), iw.TRAIL_STEP)
        # Tilting or easing, the feet stay where they are; the heading still follows the IMU.
        where = (track.x, track.y, len(track.trail))
        self.walk_for(0.5, (0.3, 0.0), turn=0.4, heading=last, state=4)
        self.assertEqual((track.x, track.y, len(track.trail)), where)
        self.assertAlmostEqual(track.heading, math.pi / 2 + 0.2, delta=1e-3)
        # A new session carries on from the heading shown, whatever the IMU reads by then.
        self.walk.stop()
        self.walk.feed(status(0, reason=1, legs=STAND))
        shown = track.heading
        self.walk.start()
        self.walk_for(0.2, (0.0, 0.0), heading=-2.0)
        self.assertAlmostEqual(track.heading, shown, delta=1e-6)
        track.reset()
        self.assertEqual((track.x, track.y, track.heading, track.trail), (0.0, 0.0, 0.0, [(0.0, 0.0)]))

    def test_a_gap_in_the_replies_counts_for_at_most_a_tenth_of_a_second(self):
        self.walk.start()
        self.walk.feed(status(2, command=(0.5, 0.0), legs=STAND, robot_ms=1000))
        self.walk.feed(status(2, command=(0.5, 0.0), legs=STAND, robot_ms=3000))
        self.assertAlmostEqual(self.walk.track.x, 0.5 * iw.MAX_STEP_S)

    def test_the_legs_own_steps_walk_the_track_on_from_where_3d_control_left_it(self):
        track = self.walk.track
        self.walk.start()
        last = self.walk_for(0.5, (0.2, 0.0), turn=math.pi, heading=0.0)   # a quarter turn left
        x, y, heading, points = track.x, track.y, track.heading, len(track.trail)
        self.walk.stop()
        self.walk.feed(status(0, reason=1, legs=STAND, heading=last))
        # Out of 3D control (robot_view.Steps): 5 cm ahead, 1 cm to the left, a quarter turn right.
        for _ in range(50):
            track.walk(0.001, 0.0002, -math.pi / 100)
        self.assertAlmostEqual(track.heading, heading - math.pi / 2)
        self.assertLess(track.y - y, 0.051)                                 # nose along +y, then curving right
        self.assertGreater(track.y - y, 0.02)
        self.assertGreater(track.x - x, 0.02)
        self.assertGreater(len(track.trail), points + 3)
        for (x0, y0), (x1, y1) in zip(track.trail, track.trail[1:]):
            self.assertGreaterEqual(math.hypot(x1 - x0, y1 - y0), iw.TRAIL_STEP)
        # 3D control carries on from there.
        where = (track.x, track.y, track.heading)
        self.walk.start()
        self.walk_for(0.2, (0.0, 0.0), heading=2.0)
        self.assertEqual((track.x, track.y), where[:2])
        self.assertAlmostEqual(track.heading, where[2], delta=1e-6)

    def test_without_the_pose_fields_the_track_turns_at_the_commanded_rate(self):
        self.walk.start()
        for _ in range(51):
            self.walk.feed(status(2, command=(0.0, 1.0)))
            self.clock[0] += 0.02
        self.assertAlmostEqual(self.walk.track.heading, 1.0, delta=1e-6)
        self.assertIsNone(self.walk.legs)


class KeyTests(unittest.TestCase):
    def test_i_and_the_xbox_right_bumper_are_free(self):
        keys = list(KEYBOARD_MAPPING['actions'].values()) + list(KEYBOARD_MAPPING['movement'].values())
        self.assertEqual(keys.count(pygame.K_i), 1)
        xbox = JOYSTICK_CONFIG['controllers']['Xbox Series X Controller']['buttons']
        self.assertEqual(len(set(xbox.values())), len(xbox))
        self.assertEqual(xbox[JOYSTICK_CONFIG['per_leg_action_mapping']['imu_walk']], 'rightshoulder')


if __name__ == '__main__':
    unittest.main()
