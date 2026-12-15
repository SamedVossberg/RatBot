"""The game controller (control_config.py, input_handler.py): Xbox buttons by SDL name, the biomimetic legs' layout,
keys next to the pad, and the controls panel's controller column. No pad needs to be connected."""
import os
os.environ.setdefault('SDL_VIDEODRIVER', 'dummy')
os.environ.setdefault('SDL_AUDIODRIVER', 'dummy')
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
import control_config as cc
import input_handler as ih
from control_panel import ControlPanel
from test_startup_gui import FakeLink
from test_leg_detection import SQURO_WALLS
from test_stand_up import RESTING

# SDL's mapping for the Xbox Series X pad on macOS (HIDAPI driver), as pygame 2.6 reports it.
MACOS = {'a': 'b0', 'b': 'b1', 'back': 'b4', 'dpdown': 'b12', 'dpleft': 'b13', 'dpright': 'b14', 'dpup': 'b11',
         'guide': 'b5', 'leftshoulder': 'b9', 'leftstick': 'b7', 'lefttrigger': 'a4', 'leftx': 'a0', 'lefty': 'a1',
         'rightshoulder': 'b10', 'rightstick': 'b8', 'righttrigger': 'a5', 'rightx': 'a2', 'righty': 'a3',
         'start': 'b6', 'x': 'b2', 'y': 'b3', 'misc1': 'b15'}
A, B, X, Y, VIEW, MENU, LEFT_STICK_CLICK, LB, RB = 0, 1, 2, 3, 4, 6, 7, 9, 10


class Pad:
    """Stands in for pygame.joystick.Joystick."""

    def __init__(self, name='Xbox Series X Controller', axes=(0.0, 0.0), buttons=()):
        self.name, self.axes, self.buttons = name, list(axes), set(buttons)

    def get_name(self):
        return self.name

    def get_axis(self, index):
        return self.axes[index] if index < len(self.axes) else 0.0

    def get_button(self, index):
        return index in self.buttons

    def quit(self):
        pass


def mapping(sdl=MACOS, name='Xbox Series X Controller'):
    with patch.object(cc, 'sdl_mapping', return_value=sdl):
        return cc.get_joystick_mapping(Pad(name))


def press(button):
    return pygame.event.Event(pygame.JOYBUTTONDOWN, button=button, joy=0, instance_id=0)


class Keys:
    """pygame.key.get_pressed() with these keys held."""

    def __init__(self, *held):
        self.held = set(held)

    def __getitem__(self, key):
        return key in self.held


class MappingTests(unittest.TestCase):
    def test_xbox_on_macos_takes_sdls_numbers(self):
        m = mapping()
        self.assertEqual(m['per_leg_actions'], {'stand': A, 'get_up': B, 'jump': X, 'rear': Y, 'switch_gait': LB,
                                                'imu_walk': RB, 'battery': VIEW, 'exit': MENU})
        self.assertEqual(m['axes']['horizontal'], 0)
        self.assertEqual(m['axes']['vertical'], 1)
        # The left stick's click (7) and the Xbox button (5) do nothing: the old numbers made them exit and 3D control.
        for actions in (m['actions'], m['per_leg_actions']):
            self.assertNotIn(LEFT_STICK_CLICK, actions.values())
            self.assertNotIn(5, actions.values())
        self.assertEqual(cc.action_labels(m, per_leg=True)['imu_walk'], 'RB')
        self.assertEqual(cc.action_labels(m, per_leg=False)['switch_gait'], 'A')

    def test_xbox_without_an_sdl_mapping_takes_xinputs_numbers(self):
        m = mapping(sdl={})
        self.assertEqual((m['per_leg_actions']['imu_walk'], m['per_leg_actions']['exit'],
                          m['per_leg_actions']['battery'], m['actions']['reset']), (5, 7, 6, 4))

    def test_a_pad_sdl_knows_gets_the_xbox_layout(self):
        sdl = dict(MACOS, a='b1', b='b2', leftx='a2', lefty='a3')
        m = mapping(sdl, name='DualSense Wireless Controller')
        self.assertTrue(m['recognized'])
        self.assertEqual((m['per_leg_actions']['stand'], m['per_leg_actions']['get_up']), (1, 2))
        self.assertEqual((m['axes']['horizontal'], m['axes']['vertical']), (2, 3))

    def test_an_unknown_pad_keeps_the_generic_numbers(self):
        m = mapping(sdl={}, name='Some Joystick')
        self.assertFalse(m['recognized'])
        self.assertEqual(m['per_leg_actions']['stand'], cc.JOYSTICK_CONFIG['controllers']['Generic Controller']
                         ['buttons']['bottom'])
        self.assertEqual(cc.action_labels(m, per_leg=True)['stand'], 'Btn 1')

    def test_the_right_stick_tilts_the_body(self):
        """By SDL name (macOS numbers it 2 and 3, Linux' xpad 3 and 4), XInput's numbers without a mapping, and none
        for pads whose layout has no right stick."""
        self.assertEqual((mapping()['axes']['tilt_horizontal'], mapping()['axes']['tilt_vertical']), (2, 3))
        linux = dict(MACOS, lefttrigger='a2', rightx='a3', righty='a4', righttrigger='a5')
        self.assertEqual((mapping(linux)['axes']['tilt_horizontal'], mapping(linux)['axes']['tilt_vertical']), (3, 4))
        self.assertEqual((mapping(sdl={})['axes']['tilt_horizontal'], mapping(sdl={})['axes']['tilt_vertical']), (2, 3))
        self.assertNotIn('tilt_vertical', mapping(sdl={}, name='Some Joystick')['axes'])

    def test_the_triggers_turn_the_head(self):
        """LT and RT by SDL name, XInput's numbers without a mapping, none for pads without them in their layout."""
        self.assertEqual((mapping()['axes']['head_left'], mapping()['axes']['head_right']), (4, 5))
        self.assertEqual((mapping(sdl={})['axes']['head_left'], mapping(sdl={})['axes']['head_right']), (4, 5))
        self.assertNotIn('head_left', mapping(sdl={}, name='Some Joystick')['axes'])

    def test_every_layout_gives_each_action_its_own_button(self):
        for name in cc.JOYSTICK_CONFIG['controllers']:
            for sdl in (MACOS, {}):
                m = mapping(sdl, name)
                for actions in (m['actions'], m['per_leg_actions']):
                    with self.subTest(name=name, sdl=bool(sdl)):
                        self.assertEqual(len(set(actions.values())), len(actions))

    def test_every_button_action_has_a_key(self):
        for layout in ('action_mapping', 'per_leg_action_mapping'):
            for action in cc.JOYSTICK_CONFIG[layout]:
                self.assertIn(action, cc.KEYBOARD_MAPPING['actions'])


class InputTests(unittest.TestCase):
    def setUp(self):
        pygame.init()

    def tearDown(self):
        pygame.quit()

    def handler(self, per_leg=True, pad=None):
        return ih.InputHandler(True, pad or Pad(), mapping(), per_leg=per_leg)

    def test_a_stands_up_the_biomimetic_legs_and_switches_the_q8_gait(self):
        biomimetic, q8 = self.handler(per_leg=True), self.handler(per_leg=False)
        self.assertTrue(biomimetic.pressed_once('stand', [press(A)]))
        self.assertFalse(biomimetic.pressed_once('switch_gait', [press(A)]))
        self.assertFalse(q8.pressed_once('stand', [press(A)]))
        self.assertTrue(q8.pressed_once('switch_gait', [press(A)]))
        self.assertTrue(biomimetic.pressed_once('imu_walk', [press(RB)]))
        self.assertFalse(biomimetic.pressed_once('imu_walk', [press(5)]))

    def test_right_stick(self):
        handler = self.handler(pad=Pad(axes=(0.3, -0.8, 0.5, -0.9)))
        self.assertEqual(handler.right_stick(), (0.5, 0.9))              # up on the stick is forward
        generic = ih.InputHandler(True, Pad(axes=(0, 0, 1, 1)), mapping(sdl={}, name='Some Joystick'), per_leg=True)
        self.assertEqual(generic.right_stick(), (0.0, 0.0))
        self.assertEqual(ih.InputHandler(False).right_stick(), (0.0, 0.0))

    def test_the_triggers_turn_the_head_as_the_arrows_do(self):
        pad = Pad(axes=[0.0] * 6)
        handler = self.handler(pad=pad)
        with patch.object(pygame.key, 'get_pressed', return_value=Keys()):
            for left, right, direction in ((-1.0, -1.0, 0), (0.0, 0.0, 0), (-1.0, 1.0, 1), (0.8, -1.0, -1),
                                           (1.0, 1.0, 0), (0.2, 0.2, 0)):
                pad.axes[4], pad.axes[5] = left, right            # released reads -1 or 0, pulled up to 1
                self.assertEqual(handler.head_direction(), direction, (left, right))
            pad.axes[4] = 1.0
            self.assertEqual(ih.InputHandler(False).head_direction(), 0)
        with patch.object(pygame.key, 'get_pressed', return_value=Keys(pygame.K_RIGHT)):
            self.assertEqual(handler.head_direction(), 0)            # right arrow and left trigger
            pad.axes[4] = -1.0
            self.assertEqual(handler.head_direction(), 1)

    def test_keys_still_work_with_a_pad(self):
        handler = self.handler()
        t = [pygame.event.Event(pygame.KEYDOWN, key=pygame.K_t)]
        self.assertTrue(handler.pressed_once('stand', t))
        with patch.object(pygame.key, 'get_pressed', return_value=Keys(pygame.K_b)):
            self.assertTrue(handler.is_action_pressed('battery'))
        with patch.object(pygame.key, 'get_pressed', return_value=Keys()):
            self.assertFalse(handler.is_action_pressed('battery'))
            self.assertTrue(self.handler(pad=Pad(buttons={VIEW})).is_action_pressed('battery'))

    def test_the_stick_unless_keys_are_held(self):
        handler = self.handler(pad=Pad(axes=(0.3, -0.8)))
        with patch.object(pygame.key, 'get_pressed', return_value=Keys()):
            self.assertEqual(handler.stick(), (0.3, 0.8))             # up on the stick is forward
            self.assertEqual(handler.get_movement_direction(), 'fr_0.75')
        with patch.object(pygame.key, 'get_pressed', return_value=Keys(pygame.K_s)):
            self.assertEqual(handler.stick(), (0.0, -cc.KEYBOARD_STICK))
        centred = self.handler(pad=Pad(axes=(0.02, 0.05)))
        with patch.object(pygame.key, 'get_pressed', return_value=Keys(pygame.K_a)):
            self.assertEqual(centred.get_movement_direction(), 'l')


class PanelTests(unittest.TestCase):
    def setUp(self):
        pygame.init()

    def tearDown(self):
        pygame.quit()

    def test_the_controller_column_names_each_button(self):
        panel = ControlPanel(ROOT / 'docs' / 'poses', True, mapping(), design_key='BIOMIMETIC', model_view=False)
        self.assertEqual({a: panel._pad.get(a) for a in ('stand', 'rear', 'jump', 'get_up', 'imu_walk', 'high_jump')},
                         {'stand': 'A', 'rear': 'Y', 'jump': 'X', 'get_up': 'B', 'imu_walk': 'RB',
                          'high_jump': None})
        self.assertEqual(panel._control('imu_walk'), 'I / RB')
        panel.set_design('Q8')
        self.assertEqual(panel._pad.get('switch_gait'), 'A')
        keyboard = ControlPanel(ROOT / 'docs' / 'poses', design_key='BIOMIMETIC', model_view=False)
        self.assertEqual(keyboard._control('imu_walk'), 'I')

    def test_the_head_row_shows_the_triggers(self):
        rows = []
        original = ControlPanel._pad_button
        with patch.object(ControlPanel, '_pad_button', lambda self, panel, pad, *a: rows.append(pad)):
            ControlPanel(ROOT / 'docs' / 'poses', True, mapping(), design_key='BIOMIMETIC', model_view=False)
            self.assertIn('LT/RT', rows)
            rows.clear()
            ControlPanel(ROOT / 'docs' / 'poses', True, mapping(sdl={}, name='Some Joystick'),
                         design_key='BIOMIMETIC', model_view=False)
            self.assertNotIn('LT/RT', rows)
        self.assertIs(ControlPanel._pad_button, original)

    def test_the_right_stick_has_a_row_with_a_pad(self):
        rows = []
        with patch.object(ControlPanel, '_text', lambda self, panel, text, *a: rows.append(text)):
            ControlPanel(ROOT / 'docs' / 'poses', True, mapping(), design_key='BIOMIMETIC', model_view=False)
            self.assertIn('Tilt body (right stick)', rows)
            rows.clear()
            ControlPanel(ROOT / 'docs' / 'poses', design_key='BIOMIMETIC', model_view=False)
            self.assertNotIn('Tilt body (right stick)', rows)


class GuiTests(unittest.TestCase):
    """operate.py with a pad: the buttons reach the robot."""

    def setUp(self):
        self.home = tempfile.TemporaryDirectory()
        self.patch_home = patch.dict(os.environ, {'Q8BOT_HOME': self.home.name})
        self.patch_home.start()

    def tearDown(self):
        self.patch_home.stop()
        self.home.cleanup()

    def run_gui(self, script, frames=600, pad=None, link=None):
        link = link or FakeLink(RESTING, SQURO_WALLS)
        frame = [0]

        def events():
            frame[0] += 1
            if frame[0] >= frames:
                return [pygame.event.Event(pygame.QUIT)]
            step = script.get(frame[0], [])
            return step() if callable(step) else step

        pygame.init()
        with patch.object(ih, 'detect_and_init_joystick', return_value=(True, pad or Pad(), mapping())), \
             patch.object(cc, 'sdl_mapping', return_value=MACOS), \
             patch('espnow.q8_espnow', return_value=link), \
             patch('helpers.XiaoPortFinder.validate', return_value=True), \
             patch.object(pygame.event, 'get', side_effect=events), \
             patch('time.sleep'), \
             patch.object(sys, 'argv', ['operate.py', 'mock-port', '--legs', 'BIOMIMETIC']):
            runpy.run_path(str(ROOT / 'ratbot' / 'operate.py'), run_name='__main__')
        pygame.quit()
        return link, frame[0]

    def test_a_stands_the_robot_up(self):
        link, _ = self.run_gui({12: [press(A)]})
        self.assertIn('arm', link.kinds())
        self.assertEqual(link.calls[-1], ('torque', 0))

    def test_menu_exits_and_the_stick_click_does_not(self):
        link, frames = self.run_gui({12: [press(MENU)]})
        self.assertLess(frames, 20)
        self.assertNotIn('arm', link.kinds())
        self.assertEqual(link.calls[-1], ('torque', 0))
        _, frames = self.run_gui({12: [press(LEFT_STICK_CLICK)]}, frames=60)
        self.assertEqual(frames, 60)

    def test_the_right_stick_tilts_the_standing_robot(self):
        """Lying, a push only says to stand up first; standing, it starts a tilt (mode 3) with the right stick."""
        class Link(FakeLink):
            def send_stick(self, x, y, seq, mode, rx=0.0, ry=0.0):
                self.calls.append(('stick', mode, round(rx, 3), round(ry, 3)))
                return True

        pad, link = Pad(axes=[0.0] * 6), Link(RESTING, SQURO_WALLS)

        def push(rx, ry, standing=False):
            def step():
                # Standing once the stand-up's closing joint check (its second telemetry) has been asked for.
                if not standing or link.kinds().count('telemetry') >= 2:
                    pad.axes[2], pad.axes[3] = rx, ry
                return []
            return step

        script = {5: push(0.0, -0.8), 8: push(0.0, 0.0), 12: [press(A)]}
        script.update({n: push(0.6, -0.5, standing=True) for n in range(13, 1500)})
        self.run_gui(script, frames=1500, pad=pad, link=link)
        sticks = [c for c in link.calls if c[0] == 'stick']
        self.assertIn('arm', link.kinds())
        self.assertLess(link.kinds().index('arm'), link.calls.index(sticks[0]))   # not before standing
        self.assertEqual(sticks[0][1], 0)                                         # the stop packet arms it
        self.assertIn(('stick', 3, 0.6, 0.5), sticks)

    def test_3d_control_stays_on_through_a_robot_restart(self):
        """RB from standing switches 3D control on. The robot restarts mid-walk (a brownout) and comes back with torque
        off: the GUI releases the legs, stands the robot up again and walks on without another press. RT turns the
        head meanwhile."""
        from test_imu_walk import STAND

        class Robot(FakeLink):
            turn_offsets = [0] * 8
            walked, restarted, powered, uptime = 0, False, True, 500

            def send_stick(self, x, y, seq, mode, rx=0.0, ry=0.0):
                self.calls.append(('stick', mode))
                if mode != 1:
                    return True
                self.walked += 1
                if self.walked == 40 and not self.restarted:
                    self.restarted, self.powered, self.uptime = True, False, 2      # brownout
                self.status(2 if self.powered else 0, 0 if self.powered else 10)    # 10: torque is off
                return True

            def status(self, state, reason):
                d = [0] * 100
                d[0], d[1], d[2], d[3] = 61005, state, reason, 3
                d[4:12] = [32768] * 5 + [32768 - 10000, 32768, 32768]
                d[26], d[27] = (9, self.uptime)
                d[33], d[34:42] = 1, [32768 + round(a * 20) for a in STAND]
                self._reply(d)

            def arm(self, positions):
                self.powered = True
                return super().arm(positions)

        link, pad = Robot(RESTING, SQURO_WALLS), Pad(axes=[0.0] * 6)
        presses = []

        def standing_then_rb(step):
            def act():
                standing = link.kinds().count('telemetry') >= 2
                if standing and step not in presses:
                    presses.append(step)
                    pad.axes[5] = 1.0                                      # RT held from here on
                    return [press(RB)]
                return []
            return act

        script = {12: [press(A)]}
        script.update({n: standing_then_rb('on') for n in range(13, 400)})
        self.run_gui(script, frames=3000, pad=pad, link=link)
        kinds = link.kinds()
        sticks = [i for i, k in enumerate(kinds) if k == 'stick']
        restart = next(i for i, c in enumerate(link.calls) if c == ('stick', 1) and link.walked and
                       sum(1 for d in link.calls[:i + 1] if d == ('stick', 1)) == 40)
        after = kinds[restart:]
        self.assertTrue(link.restarted)
        self.assertEqual(presses, ['on'])                                  # one press: it stayed on
        self.assertIn('torque', after)                                     # the legs released...
        released = restart + after.index('torque')
        self.assertEqual(link.calls[released], ('torque', 0))
        rearmed = released + kinds[released:].index('arm')                 # ...stood up again...
        self.assertLess(released, rearmed)
        walking_again = [i for i in sticks if i > rearmed and link.calls[i] == ('stick', 1)]
        self.assertGreater(len(walking_again), 10)                         # ...and walking again
        first_walk = link.calls.index(('stick', 1))
        heads = [c for c in link.calls[first_walk:restart] if c[0] == 'head']
        self.assertGreater(len(heads), 3)                                  # the head turned during 3D control
        self.assertEqual([c[1] for c in heads], sorted((c[1] for c in heads), reverse=True))   # right: negative

    def test_a_fall_in_3d_control_releases_torque_and_a_walks_on(self):
        """The robot tips over in switched-on 3D control: the GUI releases torque and does not get it up by itself.
        A stands it up again, and it walks on without another RB."""
        from test_imu_walk import STAND

        class Robot(FakeLink):
            turn_offsets = [0] * 8
            walked, fallen = 0, False

            def send_stick(self, x, y, seq, mode, rx=0.0, ry=0.0):
                self.calls.append(('stick', mode))
                if mode != 1:
                    return True
                self.walked += 1
                fall = self.walked == 40
                self.fallen = self.fallen or fall
                d = [0] * 100
                d[0], d[1], d[2], d[3] = 61005, 0 if fall else 2, 4 if fall else 0, 3    # 4: tipped over
                d[4:12] = [32768] * 5 + [32768 - 10000, 32768, 32768]
                d[33], d[34:42] = 1, [32768 + round(a * 20) for a in STAND]
                self._reply(d)
                return True

        link, presses = Robot(RESTING, SQURO_WALLS), []

        def when(ready, button, step):
            def act():
                if ready() and step not in presses:
                    presses.append(step)
                    return [press(button)]
                return []
            return act

        standing = lambda: link.kinds().count('telemetry') >= 2
        released = lambda: link.fallen and ('torque', 0) in link.calls
        script = {12: [press(A)]}
        script.update({n: when(standing, RB, 'on') for n in range(13, 400)})
        # Lying released for a while (nothing moves), then A.
        script.update({n: when(released, A, 'stand') for n in range(900, 1000)})
        self.run_gui(script, frames=3000, link=link)
        self.assertEqual(presses, ['on', 'stand'])
        fall = [i for i, c in enumerate(link.calls) if c == ('stick', 1)][39]
        after = link.calls[fall + 1:]
        self.assertEqual(after[0], ('torque', 0))                          # released at once
        stood = next(i for i, c in enumerate(after) if c[0] == 'telemetry')
        self.assertFalse(any(c[0] in ('move', 'arm') for c in after[:stood]))      # no get-up by itself
        self.assertNotIn(('stick', 1), after[:stood])
        rearmed = stood + [c[0] for c in after[stood:]].index('arm')       # A stood it up...
        self.assertGreater(after[rearmed:].count(('stick', 1)), 10)        # ...and it walks on


if __name__ == '__main__':
    unittest.main()
