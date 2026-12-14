"""The steering knob (steering_knob.py): the on-screen left stick 3D control takes from the mouse instead of the Xbox
stick, its place in the panel, and the stick packets it drives through the GUI."""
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
import robot_view as rv
from control_panel import KNOB_CENTRE, PICTURE, ControlPanel
from leg_designs import BIOMIMETIC
from stand_up import StandUp
from steering_knob import SteeringKnob

CX, CY = KNOB_CENTRE


def down(x, y):
    return pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=1, pos=(x, y))


def move(x, y):
    return pygame.event.Event(pygame.MOUSEMOTION, pos=(x, y), rel=(0, 0), buttons=(1, 0, 0))


def up(x, y):
    return pygame.event.Event(pygame.MOUSEBUTTONUP, button=1, pos=(x, y))


class KnobTests(unittest.TestCase):
    def setUp(self):
        self.knob = SteeringKnob((100, 100), radius=50)

    def test_dragging_up_walks_forward_and_right_turns_right(self):
        self.knob.handle_events([down(100, 100), move(125, 60)], True)
        self.assertEqual(self.knob.value, (0.5, 0.8))       # x right, y forward (screen up)
        self.knob.handle_events([move(100, 150)], True)
        self.assertEqual(self.knob.value, (0.0, -1.0))

    def test_the_stick_stays_inside_the_unit_circle(self):
        self.knob.handle_events([down(100, 100), move(400, 400)], True)
        x, y = self.knob.value
        self.assertAlmostEqual(x, 2 ** -0.5)
        self.assertAlmostEqual(y, -(2 ** -0.5))

    def test_letting_go_springs_back_to_the_centre(self):
        self.knob.handle_events([down(110, 90)], True)
        self.assertTrue(self.knob.held)
        self.assertEqual(self.knob.handle_events([up(300, 300)], False), [])
        self.assertIsNone(self.knob.value)
        self.knob.handle_events([down(110, 90)], True)
        self.assertIsNotNone(self.knob.value)
        # A release the window never saw, or the window losing focus, lets go too.
        self.knob.handle_events([], False)
        self.assertIsNone(self.knob.value)
        self.knob.handle_events([down(110, 90)], True)
        self.knob.handle_events([pygame.event.Event(pygame.WINDOWFOCUSLOST)], True)
        self.assertIsNone(self.knob.value)

    def test_clicks_elsewhere_pass_through(self):
        events = [down(300, 300), move(310, 300), up(310, 300)]
        self.assertEqual(self.knob.handle_events(events, True), events)
        self.assertIsNone(self.knob.value)
        # Moving over the knob without holding it does nothing either.
        over = move(100, 80)
        self.assertEqual(self.knob.handle_events([over], False), [over])
        self.assertIsNone(self.knob.value)


class PanelTests(unittest.TestCase):
    def setUp(self):
        pygame.init()
        self.window = pygame.Surface((1280, 800))
        self.panel = ControlPanel(ROOT / 'docs' / 'poses')
        self.panel.set_design('BIOMIMETIC')
        self.pose = StandUp(BIOMIMETIC, robot=None)

    def tearDown(self):
        self.panel.close()
        pygame.quit()

    def draw(self, walk=None):
        with patch.object(rv, 'available', return_value=False):
            self.panel.draw(self.window, 'TROT', self.pose, imu_walk=walk)

    def test_the_knob_sits_on_the_picture(self):
        knob = self.panel.knob
        self.assertTrue(PICTURE.contains(pygame.Rect(CX - knob.radius - knob.handle, CY - knob.radius - knob.handle,
                                                     2 * (knob.radius + knob.handle),
                                                     2 * (knob.radius + knob.handle))))

    def test_a_drag_on_the_knob_steers_and_does_not_turn_the_view(self):
        turned = []

        class View:
            error = None

            def orbit(self, dx, dy):
                turned.append((dx, dy))

            def close(self):
                pass

        self.draw()
        self.panel.robot_view, self.panel.active_preview = View(), 'MODEL'
        with patch.object(pygame.mouse, 'get_pressed', return_value=(True, False, False)):
            self.panel.handle_mouse([down(CX, CY), move(CX, CY - 30)])
            self.assertEqual(self.panel.knob.value, (0.0, 0.5))
            self.assertEqual(turned, [])
            self.panel.handle_mouse([up(CX, CY - 30), down(PICTURE.left + 100, PICTURE.top + 200),
                                     move(PICTURE.left + 110, PICTURE.top + 200)])
        self.assertIsNone(self.panel.knob.value)
        self.assertEqual(turned, [(10, 0)])

    def test_without_the_knob_on_screen_it_lets_go(self):
        self.draw()
        with patch.object(pygame.mouse, 'get_pressed', return_value=(True, False, False)):
            self.panel.handle_mouse([down(CX, CY - 30)])
            self.assertIsNotNone(self.panel.knob.value)
            self.panel.set_design('Q8')               # gait pictures, no 3D control
            self.panel.draw(self.window, 'TROT', self.pose)
            self.panel.handle_mouse([down(CX, CY - 30)])
        self.assertIsNone(self.panel.knob.value)

    def test_the_status_follows_3d_control(self):
        class Walk:
            engaged, wanted, state, stick, tilting = True, True, 'walking', (0.2, 0.5), False
            on, need = True, None
            status = {'needs_neutral': False, 'command': (0.31, -0.42)}

        walk = Walk()
        self.assertEqual(self.panel._knob_status(None, self.pose), 'Stand up (T), then I')
        self.pose.stage = 'standing'
        self.assertEqual(self.panel._knob_status(None, self.pose), 'I: start 3D control')
        self.assertEqual(self.panel._knob_status(walk, self.pose), '+0.31 m/s  -0.42 rad/s')
        walk.status = {'needs_neutral': False, 'command': (0.31, 0.07), 'heading_hold': True, 'heading_error': 2.4}
        self.assertEqual(self.panel._knob_status(walk, self.pose), '+0.31 m/s  hold +2°')
        walk.status = {'needs_neutral': True, 'command': (0.0, 0.0)}
        self.assertEqual(self.panel._knob_status(walk, self.pose), 'Centre it to walk')
        walk.wanted = False
        self.assertEqual(self.panel._knob_status(walk, self.pose), 'Stopping...')
        self.draw(walk)                                 # renders in every state
        walk.tilting, walk.status = True, {'tilt': (12.5, -3.0)}
        self.assertEqual(self.panel._knob_status(walk, self.pose), 'Levelling...')
        walk.wanted = True
        self.assertEqual(self.panel._knob_status(walk, self.pose), 'Tilting')
        self.draw(walk)
        self.assertTrue(self.panel._knob_shown)
        # Switched on, stopped: what it waits for.
        walk.engaged = walk.wanted = walk.tilting = False
        self.assertEqual(self.panel._knob_status(walk, self.pose), 'Waiting to walk again')
        walk.need = 'stand'
        self.assertEqual(self.panel._knob_status(walk, self.pose), 'Standing up again')
        self.draw(walk)


class GuiTests(unittest.TestCase):
    def test_the_knob_drives_3d_control_and_centres_on_release(self):
        from test_head_and_trot import GuiTests as Harness
        from test_leg_detection import SQURO_WALLS
        from test_startup_gui import FakeLink, key
        from test_stand_up import RESTING

        class Robot(FakeLink):
            """Answers 3D control as the firmware does: walking while the stick says walk, off once stopped."""

            def send_stick(self, x, y, seq, mode, rx=0.0, ry=0.0):
                self.calls.append(('stick', round(x, 3), round(y, 3), mode))
                values = [0] * 100
                values[0], values[1], values[2], values[3] = espnow.TAG_JOY, 2 if mode == 1 else 0, \
                    0 if mode != 0 or not self.walked else 1, 3
                values[4:12] = [32768] * 8
                values[18] = 0x4A
                self.walked = self.walked or mode == 1
                self._reply(values)
                return True

        link = Robot(RESTING, SQURO_WALLS)
        link.walked = False
        script = {12: key(pygame.K_t), 700: key(pygame.K_i),
                  720: [down(CX + 30, CY - 45)], 760: [move(CX + 120, CY)], 800: [up(CX + 120, CY)],
                  850: key(pygame.K_i)}
        with tempfile.TemporaryDirectory() as home, patch.dict(os.environ, {'Q8BOT_HOME': home}), \
                patch.object(pygame.mouse, 'get_pressed', return_value=(True, False, False)):
            Harness.run_gui(None, link, 950, lambda name, n: False, script=script)
        sticks = [c[1:3] for c in link.calls if c[0] == 'stick' and c[3] == 1]
        self.assertIn((0.5, 0.75), sticks)
        self.assertIn((1.0, 0.0), sticks)
        self.assertLess(sticks.index((0.5, 0.75)), sticks.index((1.0, 0.0)))
        after = sticks[len(sticks) - sticks[::-1].index((1.0, 0.0)):]
        self.assertTrue(after, 'no stick was sent after the knob was let go')
        self.assertTrue(all(s == (0.0, 0.0) for s in after))
        # I stopped it; the GUI eased the legs back to standing before torque went off.
        self.assertEqual([c[3] for c in link.calls if c[0] == 'stick'][-1], 0)
        self.assertEqual(link.calls[-1], ('torque', 0))


if __name__ == '__main__':
    unittest.main()
