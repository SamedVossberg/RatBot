'''
Written by yufeng.wu0902@gmail.com

Unified input handler for Q8bot control.
Abstracts keyboard and joystick input into a common interface.
'''

import pygame
from control_config import (
    HEAD_KEYS,
    KEYBOARD_MAPPING,
    KEYBOARD_STICK,
    TRIGGER_PULLED,
    check_joystick_compatible,
    get_joystick_mapping,
    apply_deadzone,
    get_joystick_direction
)
from helpers import Q8Logger


class InputHandler:
    """Unified input handler for both keyboard and joystick."""

    def __init__(self, use_joystick=False, joystick=None, joystick_mapping=None, per_leg=False):
        """
        Initialize input handler.

        Args:
            use_joystick: bool, True to use joystick mode
            joystick: pygame.joystick.Joystick object (if using joystick)
            joystick_mapping: dict from get_joystick_mapping() (if using joystick)
            per_leg: bool, the fitted legs have a per-leg model: their own button layout
        """
        self.use_joystick = use_joystick
        self.joystick = joystick
        self.joystick_mapping = joystick_mapping
        self.per_leg = per_leg
        self._held_action_keys = set()

    def _buttons(self):
        """Action -> joystick button, in the fitted legs' layout."""
        if not (self.use_joystick and self.joystick_mapping):
            return {}
        return self.joystick_mapping.get('per_leg_actions' if self.per_leg else 'actions', {})

    def keyboard_action_pressed_once(self, action_name, events):
        """One toggle per key press, also when a joystick is connected."""
        key = KEYBOARD_MAPPING['actions'][action_name]
        pressed = False
        for event in events:
            if event.type == pygame.WINDOWFOCUSLOST:
                self._held_action_keys.discard(key)
            elif event.type == pygame.KEYUP and event.key == key:
                self._held_action_keys.discard(key)
            elif event.type == pygame.KEYDOWN and event.key == key:
                if key not in self._held_action_keys and not getattr(event, 'repeat', False):
                    pressed = True
                self._held_action_keys.add(key)
        return pressed

    def button_pressed_once(self, action_name, events):
        """True on a press of the joystick button mapped to action_name (JOYSTICK_CONFIG action_mapping)."""
        button = self._buttons().get(action_name)
        return (button is not None and
                any(event.type == pygame.JOYBUTTONDOWN and event.button == button for event in events))

    def pressed_once(self, action_name, events):
        """One press of the action's key or of its joystick button."""
        key = self.keyboard_action_pressed_once(action_name, events)    # always: it tracks held keys
        return key or self.button_pressed_once(action_name, events)

    def stick(self):
        """The left stick as 3D control sends it: (x right, y forward), -1..1, raw (the robot applies the
        deadzone). W/A/S/D, while held, push it KEYBOARD_STICK of the way instead."""
        keys = pygame.key.get_pressed()
        move = KEYBOARD_MAPPING['movement']
        x = int(keys[move['right']]) - int(keys[move['left']])
        y = int(keys[move['forward']]) - int(keys[move['backward']])
        if self.use_joystick and self.joystick is not None and not (x or y):
            axes = self.joystick_mapping['axes'] if self.joystick_mapping else {'horizontal': 0, 'vertical': 1}
            return (self.joystick.get_axis(axes['horizontal']), -self.joystick.get_axis(axes['vertical']))
        return (x * KEYBOARD_STICK, y * KEYBOARD_STICK)

    def right_stick(self):
        """The right stick, which tilts the body: (x right, y forward), -1..1, raw (the robot applies the deadzone).
        (0, 0) without a pad that has one in its layout."""
        pad = self.use_joystick and self.joystick is not None and self.joystick_mapping
        axes = self.joystick_mapping.get('axes', {}) if pad else {}
        horizontal, vertical = axes.get('tilt_horizontal'), axes.get('tilt_vertical')
        if horizontal is None or vertical is None:
            return (0.0, 0.0)
        return (self.joystick.get_axis(horizontal), -self.joystick.get_axis(vertical))

    def get_movement_direction(self):
        """
        Get current movement direction from keyboard or joystick.

        Returns:
            str: Direction command string or None if no input
                For joystick: Can return 12 different commands (f, b, l, r, fl_0.75, fl_0.5, etc.)
                For keyboard: Returns 6 basic commands (f, b, l, r, fl, fr)
                The keys count while the joystick's stick is centred.
        """
        if self.use_joystick and self.joystick is not None:
            pygame.event.pump()
            axes = self.joystick_mapping['axes'] if self.joystick_mapping else {
                'horizontal': 0, 'vertical': 1, 'deadzone': 0.1
            }
            deadzone = axes.get('deadzone', 0.1)

            axis0 = apply_deadzone(self.joystick.get_axis(axes['horizontal']), deadzone)
            axis1 = apply_deadzone(self.joystick.get_axis(axes['vertical']), deadzone)

            # Use analog mode for joystick to get full range of commands
            direction = get_joystick_direction(axis0, axis1, analog_mode=True)
            if direction:
                return direction
        # Keyboard (also while the joystick's stick is centred) - map to basic commands
        keys = pygame.key.get_pressed()
        # Map keyboard to closest trajectory equivalents
        if keys[KEYBOARD_MAPPING['movement']['forward']]:
            return 'f'
        elif keys[KEYBOARD_MAPPING['movement']['backward']]:
            return 'b'
        elif keys[KEYBOARD_MAPPING['movement']['left']]:
            return 'l'
        elif keys[KEYBOARD_MAPPING['movement']['right']]:
            return 'r'
        elif keys[KEYBOARD_MAPPING['movement']['forward_left']]:
            return 'fl_0.75'  # Map to moderate forward-left turn
        elif keys[KEYBOARD_MAPPING['movement']['forward_right']]:
            return 'fr_0.75'  # Map to moderate forward-right turn
        return None

    def head_direction(self):
        """-1 while the left arrow or the left trigger is held, +1 for the right ones, else 0."""
        keys = pygame.key.get_pressed()
        right, left = bool(keys[HEAD_KEYS['right']]), bool(keys[HEAD_KEYS['left']])
        pad = self.use_joystick and self.joystick is not None and self.joystick_mapping
        if pad:
            axes = self.joystick_mapping.get('axes', {})
            pulled = lambda axis: axes.get(axis) is not None and self.joystick.get_axis(axes[axis]) > TRIGGER_PULLED
            right, left = right or pulled('head_right'), left or pulled('head_left')
        return int(right) - int(left)

    def is_movement_input(self):
        """
        Check if any movement input is active.

        Returns:
            bool: True if movement input detected
        """
        return self.get_movement_direction() is not None

    def is_action_pressed(self, action_name):
        """
        Check if a specific action button/key is pressed.

        Args:
            action_name: str, action name ('greet', 'battery', 'switch_gait', etc.)

        Returns:
            bool: True if action is pressed (its joystick button or its key)
        """
        button = self._buttons().get(action_name)
        if button is not None and self.joystick is not None:
            pygame.event.pump()
            if self.joystick.get_button(button):
                return True
        keys = pygame.key.get_pressed()
        if action_name in KEYBOARD_MAPPING['actions']:
            return bool(keys[KEYBOARD_MAPPING['actions'][action_name]])
        return False


def detect_and_init_joystick():
    """
    Detect and initialize compatible joystick.
    Falls back to keyboard if no compatible joystick found.

    Returns:
        tuple: (use_joystick, joystick, joystick_mapping)
            - use_joystick: bool, True if joystick should be used
            - joystick: pygame.joystick.Joystick object or None
            - joystick_mapping: dict from get_joystick_mapping() or None
    """
    pygame.joystick.init()
    joystick_count = pygame.joystick.get_count()

    Q8Logger.debug("=" * 60)
    Q8Logger.debug(f"Detected {joystick_count} joystick(s)")

    if joystick_count > 0:
        # Try each joystick until we find a compatible one
        for i in range(joystick_count):
            js = pygame.joystick.Joystick(i)
            js.init()
            Q8Logger.debug(f"\nJoystick {i}: {js.get_name()}")
            Q8Logger.debug(f"  Axes: {js.get_numaxes()}, Buttons: {js.get_numbuttons()}")

            if check_joystick_compatible(js):
                joystick_mapping = get_joystick_mapping(js)
                Q8Logger.debug(f"\n>>> Using joystick: '{js.get_name()}' <<<")

                if joystick_mapping:
                    if joystick_mapping['recognized']:
                        Q8Logger.debug(">>> Controller is RECOGNIZED (custom mapping loaded) <<<")
                    else:
                        Q8Logger.warning("Controller not recognized - using Generic Controller fallback mapping")
                else:
                    Q8Logger.warning("Error loading joystick mapping")
                    continue

                Q8Logger.debug("=" * 60)
                return True, js, joystick_mapping

    Q8Logger.debug("\n>>> No compatible joystick found - using KEYBOARD control <<<")
    Q8Logger.debug("=" * 60)
    return False, None, None
