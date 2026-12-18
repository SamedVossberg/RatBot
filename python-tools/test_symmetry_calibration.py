"""The symmetry calibration: the maths (joint_trim), its wire format, the sequence, and O in the GUI."""
import os
os.environ.setdefault('SDL_VIDEODRIVER', 'dummy')
os.environ.setdefault('SDL_AUDIODRIVER', 'dummy')
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'ratbot'))
sys.path.insert(0, str(ROOT))
import pygame
import espnow
import joint_trim as jt
import symmetry_calibration as sc
from leg_designs import BIOMIMETIC
from squro_gait import standing_positions
from test_leg_detection import HANGING
import test_startup_gui
from test_startup_gui import FakeLink, key

STANCE = standing_positions(BIOMIMETIC)


def contact(stop):
    return {'kind': 'contact', 'start': 0.0, 'stop': stop, 'bound': 90.0, 'direction': 1}


def free(stop):
    return {'kind': 'free', 'start': 0.0, 'stop': stop, 'bound': 90.0, 'direction': 1}


def stops(**joints):
    """{'FL.q1': (low, high)} -> measurement entries; None for a direction that met nothing."""
    measurement = {}
    for name, (low, high) in joints.items():
        measurement[f'{name.replace("_", ".")}-'] = contact(low) if low is not None else free(-170.0)
        measurement[f'{name.replace("_", ".")}+'] = contact(high) if high is not None else free(170.0)
    return measurement


class SolveTests(unittest.TestCase):
    def test_the_tighter_stop_lines_the_pair_up_and_both_get_one_range(self):
        # Front elbows: FL stops at -49.4 and +85.9, FR at -51.6 and +81.1. The + stops are nearer standing (51.9),
        # so the pair is lined up there: FR stops sooner and keeps its offset, FL moves 4.8 deg.
        result = jt.solve(stops(FL_q1=(-49.4, 85.9), FR_q1=(-51.6, 81.1)), STANCE)
        self.assertAlmostEqual(result['offsets'][0], 4.8, places=6)
        self.assertEqual(result['offsets'][2], 0.0)
        # Shifted, FL meets its - stop at -54.2: FR's -51.6 is the tighter. Both sides get the same range.
        for joint in (0, 2):
            self.assertAlmostEqual(result['range']['low'][joint], -51.6 + jt.RANGE_MARGIN, places=6)
            self.assertAlmostEqual(result['range']['high'][joint], 81.1 - jt.RANGE_MARGIN, places=6)
        # Joints nobody swept keep their offsets and get no range.
        self.assertEqual(result['offsets'][1], 0.0)
        self.assertIsNone(result['range']['low'][1])
        self.assertIn('lined up on the + stop', result['lines'][0])
        # The range is only logged: the calibration clamps nothing, since every gait moves both joints of a leg.
        self.assertEqual((result['low'], result['high']), ([None] * 8, [None] * 8))
        self.assertEqual(jt.wire_values(result)[1:], ([-jt.NO_LIMIT] * 8, [jt.NO_LIMIT] * 8))

    def test_new_offsets_add_to_the_calibration_in_use(self):
        current = jt.empty()
        current['offsets'][4], current['offsets'][6] = 1.5, -2.0
        result = jt.solve(stops(BL_q1=(-75.0, -10.0), BR_q1=(-80.0, -16.0)), STANCE, current)
        # Hind elbows stand at -42.6: the + stops (-10, -16) are nearer. BR stops sooner; BL moves 6 deg.
        self.assertAlmostEqual(result['offsets'][4], 1.5 + 6.0, places=6)
        self.assertAlmostEqual(result['offsets'][6], -2.0, places=6)

    def test_a_stop_read_a_turn_away_counts_on_the_standing_turn(self):
        result = jt.solve(stops(BL_q2=(60.0 + 360.0, None), BR_q2=(63.0, None)), STANCE)
        # Only - stops: BR's 63 is the tighter, so BL moves -3 deg; the + end stays open.
        self.assertAlmostEqual(result['offsets'][5], -3.0, places=6)
        self.assertAlmostEqual(result['range']['low'][5], 63.0 + jt.RANGE_MARGIN, places=6)
        self.assertIsNone(result['range']['high'][5])

    def test_a_pair_without_a_common_stop_keeps_its_offsets(self):
        result = jt.solve(stops(FL_q2=(None, 150.0), FR_q2=(70.0, None)), STANCE)
        self.assertEqual(result['offsets'][1], 0.0)
        self.assertEqual(result['offsets'][3], 0.0)
        self.assertTrue(any('no stop met on both sides' in p for p in result['problems']))
        # Each side's stop still bounds both: the range is shared.
        for joint in (1, 3):
            self.assertAlmostEqual(result['range']['low'][joint], 70.0 + jt.RANGE_MARGIN, places=6)
            self.assertAlmostEqual(result['range']['high'][joint], 150.0 - jt.RANGE_MARGIN, places=6)

    def test_sides_too_far_apart_are_left_alone(self):
        result = jt.solve(stops(FL_q1=(-40.0, 120.0), FR_q1=(-50.0, 80.0)), STANCE)
        self.assertEqual(result['offsets'][0], 0.0)
        self.assertIsNone(result['range']['high'][0])
        self.assertTrue(any('screw hole' in p for p in result['problems']))

    def test_a_stop_at_the_standing_pose_leaves_that_end_open(self):
        result = jt.solve(stops(FL_q1=(-50.0, STANCE[0] + 1.0), FR_q1=(-50.0, STANCE[0] + 1.0)), STANCE)
        self.assertIsNone(result['range']['high'][0])
        self.assertAlmostEqual(result['range']['low'][0], -48.0, places=6)

    def test_clamp_works_on_the_angles_own_turn(self):
        self.assertEqual(jt.clamp(150.0, 50.0, 140.0), 140.0)
        self.assertEqual(jt.clamp(150.0 + 360.0, 50.0, 140.0), 140.0 + 360.0)
        self.assertEqual(jt.clamp(-70.0, -60.0, None), -60.0)
        self.assertEqual(jt.clamp(100.0, -60.0, None), 100.0)
        self.assertEqual(jt.clamp(95.0, None, 90.0), 90.0)
        self.assertEqual(jt.clamp(12.3, None, None), 12.3)


class WireTests(unittest.TestCase):
    def setUp(self):
        self.sent = []
        self.link = espnow.q8_espnow.__new__(espnow.q8_espnow)
        self.link.torque_on = False
        self.link.gait_limits = None
        self.link.serialHandler = type('Port', (), {'write': lambda _, data: self.sent.append(data.decode())})()

    def test_a_calibration_goes_out_as_three_parts_and_a_commit(self):
        lows = [-jt.NO_LIMIT] * 8
        lows[0] = -123.45
        self.link.send_trim([4.8, 0, 0, 0, -29.99, 0, 0, 0], lows, [jt.NO_LIMIT] * 8)
        self.assertEqual([p.split(',')[8:10] for p in self.sent], [['15', '0'], ['15', '1'], ['15', '2'], ['15', '3']])
        self.assertTrue(self.sent[0].startswith('4.80,0.00,'))
        self.assertTrue(self.sent[1].startswith('-123.45,-1000.00,'))
        # Each fits one ESP-NOW packet, and carries the torque flag, as every command does.
        for packet in self.sent:
            self.assertLessEqual(len(packet) - 1, espnow.MAX_COMMAND_CHARS)
            self.assertTrue(packet.endswith(',0;'))

    def test_a_hold_start_probe_says_so(self):
        self.link.start_probe([0, 0, 0, 0, 40, 0, -40, 0], 140, from_hold=True)
        self.link.start_probe([10, 0, 0, 0, 0, 0, 0, 0], 140)
        self.assertTrue(self.sent[0].endswith(',7,140,1;'))
        self.assertTrue(self.sent[1].endswith(',7,140,0;'))

    def test_the_reply_decodes_with_open_ends(self):
        values = [0] * 100
        values[0], values[1], values[2] = espnow.TAG_TRIM, 0, 1
        values[3:11] = [32768 + 48] + [32768] * 7
        values[11:19] = [32768 - 496] + [32768 - 10000] * 7
        values[19:27] = [32768 + 791] + [32768 + 10000] * 7
        reply = espnow.decode_reply(values)
        self.assertEqual(reply['kind'], 'trim')
        self.assertTrue(reply['calibrated'])
        self.assertAlmostEqual(reply['offsets'][0], 4.8)
        self.assertAlmostEqual(reply['low'][0], -49.6)
        self.assertAlmostEqual(reply['high'][0], 79.1)
        self.assertIsNone(reply['low'][1])
        self.assertIsNone(reply['high'][7])

    def test_gait_frames_are_clamped_and_other_poses_are_not_touched(self):
        frame = [70.0, 107.0, 51.9, 107.0, -42.6, 76.4, -42.6, 76.4 + 360.0]
        self.assertEqual(self.link.limit(frame), frame)
        self.link.gait_limits = [(None, 60.0)] + [(None, None)] * 6 + [(None, 70.0)]
        limited = self.link.limit(frame)
        self.assertEqual(limited[0], 60.0)
        self.assertEqual(limited[1:7], frame[1:7])
        self.assertAlmostEqual(limited[7], 70.0 + 360.0)


def pump(link, calibration, clock, frames=400):
    """Robot replies to the calibration, as the GUI's drain() delivers them, frame by frame."""
    for _ in range(frames):
        while link.pending:
            reply = espnow.decode_reply(espnow.parse_values(link.pending.pop(0)))
            if reply:
                calibration.feed(reply)
        calibration.update()
        clock[0] += 0.02
        if calibration.stage in (None, 'result', 'failed', 'confirm'):
            return


# Physical stops, in model angles of the robot as it is now: FL's elbow stops 4.8 deg later than FR's going +,
# BL's shoulder 3 deg earlier than BR's going -.
WALLS = {(0, 1): 85.9, (0, -1): -49.4, (2, 1): 81.1, (2, -1): -51.6,
         (5, -1): 60.0, (7, -1): 63.0}


class SequenceTests(unittest.TestCase):
    def setUp(self):
        self.clock = [0.0]
        self.link = FakeLink(HANGING, WALLS)
        self.calibration = sc.SymmetryCalibration(self.link, clock=lambda: self.clock[0])
        self.calibration.open(BIOMIMETIC)

    def run_until(self, stage=None):
        pump(self.link, self.calibration, self.clock)
        if stage:
            self.assertEqual(self.calibration.stage, stage, self.calibration.messages)

    def test_measure_then_store(self):
        self.link.torque_on = True                 # still standing when it was opened
        self.assertEqual(self.calibration.stage, 'confirm')
        self.assertFalse(self.link.calls)          # nothing until Enter
        self.calibration.enter()
        self.run_until('result')
        kinds = self.link.kinds()
        # Released and read first; output capped before torque; armed on the pose read, then waypoints.
        self.assertEqual(self.link.calls[0], ('torque', 0))
        self.assertLess(kinds.index('query_trim'), kinds.index('telemetry'))
        self.assertLess(kinds.index('cap'), kinds.index('arm'))
        self.assertLess(kinds.index('arm'), kinds.index('move'))
        self.assertEqual(self.link.calls[kinds.index('cap')], ('cap', sc.HOLD_PWM))
        self.assertEqual(self.link.calls[kinds.index('move')][2], sc.STEP_MS)
        # Every sweep from the held standing pose, one joint of each leg at a time.
        probes = [c for c in self.link.calls if c[0] == 'probe']
        self.assertEqual(len(probes), 4)
        for call in probes:
            self.assertEqual(call[-1], 'from_hold')
            excursions = call[1]
            for leg in range(4):
                self.assertFalse(excursions[leg * 2] and excursions[leg * 2 + 1])
        last_move = [c for c in self.link.calls if c[0] == 'move'][-1]
        for got, want in zip(last_move[1], STANCE):
            self.assertAlmostEqual(got, want, places=6)
        # Released once measured; nothing stored yet.
        self.assertEqual(self.link.calls[-1], ('torque', 0))
        self.assertNotIn('send_trim', kinds)
        result = self.calibration.result
        self.assertAlmostEqual(result['offsets'][0], 4.8, delta=0.1)
        self.assertAlmostEqual(result['offsets'][5], -3.0, delta=0.1)
        self.calibration.enter()
        self.run_until(None)
        stored = self.link.trim
        self.assertAlmostEqual(stored[0][0], 4.8, delta=0.1)
        self.assertEqual(stored[1][5], -jt.NO_LIMIT)
        # Nothing clamps the GUI's gait frames.
        self.assertEqual(self.link.gait_limits, [(None, None)] * 8)
        self.assertTrue(any('stored' in text for _, text in self.calibration.messages))

    def test_esc_mid_sweep_aborts_and_releases(self):
        original = self.link.start_probe
        self.link.start_probe = lambda *a, **k: self.link.calls.append(('probe',) + a)   # no reply: still sweeping
        self.calibration.enter()
        self.run_until()
        self.assertEqual(self.calibration.stage, 'probing')
        self.calibration.cancel()
        self.assertFalse(self.calibration.active)
        self.assertEqual(self.link.calls[-2:], [('abort',), ('torque', 0)])
        self.link.start_probe = original

    def test_a_failed_sweep_is_diagnosed_and_the_legs_released(self):
        def refuse(excursions, pwm, from_hold=False):
            self.link.calls.append(('probe', list(excursions), pwm))
            values = [0] * 100
            values[0], values[1] = espnow.TAG_PROBE, 8
            self.link._reply(values)
        self.link.start_probe = refuse
        self.calibration.enter()
        self.run_until('failed')
        self.assertIn(('torque', 0), self.link.calls[-3:])
        self.assertIn('pushed out of place', self.calibration.error)
        self.assertNotIn('send_trim', self.link.kinds())

    def test_old_firmware_is_named(self):
        self.link.query_trim = lambda: self.link.calls.append(('query_trim',))   # no reply
        self.calibration.enter()
        for _ in range(200):
            self.calibration.update()
            self.clock[0] += 0.02
        self.assertEqual(self.calibration.stage, 'failed')
        self.assertIn('firmware', self.calibration.diagnosis.action)
        self.assertNotIn('arm', self.link.kinds())

    def test_backspace_clears_the_stored_calibration(self):
        self.link.trim = ([1.0] * 8, [-50.0] * 8, [80.0] * 8)
        self.link.gait_limits = [(-50.0, 80.0)] * 8
        self.calibration.clear()
        self.run_until(None)
        self.assertIsNone(self.link.trim)
        self.assertIsNone(self.link.gait_limits)
        self.assertNotIn('arm', self.link.kinds())

    def test_the_robot_refusing_it_is_reported(self):
        self.calibration.enter()
        self.run_until('result')
        self.link.torque_on = True                 # say something armed the legs meanwhile
        self.calibration.enter()
        self.run_until('failed')
        self.assertIsNone(self.link.trim)
        self.assertIn('holds torque', self.calibration.error)


class GuiTests(unittest.TestCase):
    run_gui = test_startup_gui.StartupGuiTests.run_gui

    def setUp(self):
        pygame.init()
        self.home = tempfile.TemporaryDirectory()
        self.patch_home = patch.dict(os.environ, {'Q8BOT_HOME': self.home.name})
        self.patch_home.start()

    def tearDown(self):
        self.patch_home.stop()
        self.home.cleanup()
        pygame.quit()

    def test_o_measures_and_enter_stores(self):
        link = FakeLink(HANGING, WALLS)
        marks = self.run_gui(link, {
            5: ('open', key(pygame.K_o)),
            6: ('start', key(pygame.K_RETURN)),
            380: ('store', key(pygame.K_RETURN)),
        }, frames=420, argv=('--legs', 'BIOMIMETIC'))
        self.assertIn(('query_trim',), link.calls[:marks['open']])        # asked at the start
        during = link.calls[marks['start']:marks['store']]
        self.assertEqual(len([c for c in during if c[0] == 'probe']), 4)
        self.assertTrue(all(c[-1] == 'from_hold' for c in during if c[0] == 'probe'))
        self.assertIsNotNone(link.trim)
        self.assertAlmostEqual(link.trim[0][0], 4.8, delta=0.1)
        self.assertIsNotNone(link.gait_limits)

    def test_esc_closes_it_without_quitting(self):
        link = FakeLink(HANGING, WALLS)
        marks = self.run_gui(link, {
            5: ('open', key(pygame.K_o)),
            8: ('escape', key(pygame.K_ESCAPE)),
            10: ('battery', key(pygame.K_b)),
        }, frames=14, argv=('--legs', 'BIOMIMETIC'))
        self.assertNotIn('arm', link.kinds())
        # Still running after Esc: the program quit only on the QUIT at the end, releasing torque.
        self.assertEqual(link.calls[-1], ('torque', 0))
        self.assertNotIn('send_trim', link.kinds())


if __name__ == '__main__':
    unittest.main()
