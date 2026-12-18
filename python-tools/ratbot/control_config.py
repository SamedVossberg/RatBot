'''
Written by yufeng.wu0902@gmail.com

Control mappings configuration for Q8bot.
Defines keyboard and joystick control schemes using a two-layer mapping system.
'''

import pygame
from helpers import Q8Logger

# =============================================================================
# KEYBOARD CONFIGURATION
# =============================================================================

# Held keys that turn the head; Down centres it (an action below).
HEAD_KEYS = {'left': pygame.K_LEFT, 'right': pygame.K_RIGHT}

KEYBOARD_MAPPING = {
    'movement': {
        'forward': pygame.K_w,
        'backward': pygame.K_s,
        'left': pygame.K_a,
        'right': pygame.K_d,
        'forward_left': pygame.K_q,
        'forward_right': pygame.K_e,
    },
    'actions': {
        'sit': pygame.K_p,
        'rear': pygame.K_u,
        'greet': pygame.K_h,
        'battery': pygame.K_b,
        'switch_gait': pygame.K_g,
        'jump': pygame.K_j,
        'high_jump': pygame.K_k,      # per-leg legs only: the jump made for P gain 800
        'reset': pygame.K_r,
        'exit': pygame.K_ESCAPE,
        'record': pygame.K_z,
        'show_range': pygame.K_c,
        'change_legs': pygame.K_l,
        'stand': pygame.K_t,
        'get_up': pygame.K_f,
        'centre_head': pygame.K_DOWN,
        'swap_head': pygame.K_y,
        'recover': pygame.K_x,
        'imu_walk': pygame.K_i,       # per-leg legs: 3D control, the stick walks the IMU policy (imu_walk.py)
        'symmetry': pygame.K_o,       # per-leg legs: the symmetry calibration (symmetry_calibration.py)
    }
}

# 3D control without a joystick: W/S and A/D push the stick this far (about
# 0.22 m/s and 0.37 rad/s after the robot's curve).
KEYBOARD_STICK = 0.5

# =============================================================================
# JOYSTICK CONFIGURATION
# =============================================================================

# Joystick configuration embedded as Python dictionary
# This configuration defines controller mappings and action bindings
JOYSTICK_CONFIG = {
    "controllers": {
        "Nintendo Switch Joy-Con (R)": {
            "axes": {
                "horizontal": 0,
                "vertical": 1,
                "deadzone": 0.2
            },
            "buttons": {
                "top": 2,
                "bottom": 1,
                "left": 3,
                "right": 0,
                "side1": 16,
                "side2": 18
            }
        },
        "Controller for PC": {
            "axes": {
                "horizontal": 0,
                "vertical": 1,
                "deadzone": 0.1
            },
            "buttons": {
                "top": 0,
                "bottom": 2,
                "left": 3,
                "right": 1,
                "side1": 4,
                "side2": 9
            }
        },
        # Named by SDL's game controller layout instead of numbered: the
        # numbers depend on the driver. On macOS RB is button 10 and 7 is the
        # left stick's click; under XInput (Windows) RB is 5 and 7 is Menu.
        "Xbox Series X Controller": {
            "axes": {
                "horizontal": "leftx",
                "vertical": "lefty",
                "tilt_horizontal": "rightx",    # the right stick tilts the body
                "tilt_vertical": "righty",
                "head_left": "lefttrigger",     # the triggers turn the head
                "head_right": "righttrigger",
                "deadzone": 0.1
            },
            "buttons": {
                "top": "y",
                "bottom": "a",
                "left": "x",
                "right": "b",
                "side1": "leftshoulder",
                "side2": "start",
                "side3": "rightshoulder",
                "side4": "back"
            }
        },
        # Any other pad SDL knows (other Xbox models, PlayStation, ...): SDL
        # gives it the Xbox layout.
        "Game controller": {
            "axes": {
                "horizontal": "leftx",
                "vertical": "lefty",
                "tilt_horizontal": "rightx",    # the right stick tilts the body
                "tilt_vertical": "righty",
                "head_left": "lefttrigger",     # the triggers turn the head
                "head_right": "righttrigger",
                "deadzone": 0.1
            },
            "buttons": {
                "top": "y",
                "bottom": "a",
                "left": "x",
                "right": "b",
                "side1": "leftshoulder",
                "side2": "start",
                "side3": "rightshoulder",
                "side4": "back"
            }
        },
        "Generic Controller": {
            "axes": {
                "horizontal": 0,
                "vertical": 1,
                "deadzone": 0.2
            },
            "buttons": {
                "top": 0,
                "bottom": 1,
                "left": 2,
                "right": 3,
                "side1": 4,
                "side2": 5
            }
        }
    },
    "requirements": {
        "min_axes": 2,
        "min_buttons": 6
    },
    # Legs that walk the Q8 gaits.
    "action_mapping": {
        "greet": "top",
        "battery": "right",
        "switch_gait": "bottom",
        "jump": "left",
        "reset": "side1",
        "exit": "side2"
    },
    # Legs with a per-leg model (biomimetic): stand up, 3D control on the stick.
    "per_leg_action_mapping": {
        "stand": "bottom",
        "get_up": "right",
        "jump": "left",
        "rear": "top",
        "switch_gait": "side1",
        "imu_walk": "side3",
        "battery": "side4",
        "exit": "side2"
    }
}

# SDL game controller names: how the controls panel labels them, and their
# numbers under XInput, for an Xbox pad SDL has no mapping for.
PAD_LABELS = {'a': 'A', 'b': 'B', 'x': 'X', 'y': 'Y', 'leftshoulder': 'LB', 'rightshoulder': 'RB',
              'back': 'VIEW', 'start': 'MENU'}
XINPUT_NUMBERS = {'a': 'b0', 'b': 'b1', 'x': 'b2', 'y': 'b3', 'leftshoulder': 'b4', 'rightshoulder': 'b5',
                  'back': 'b6', 'start': 'b7', 'leftx': 'a0', 'lefty': 'a1', 'rightx': 'a2', 'righty': 'a3',
                  'lefttrigger': 'a4', 'righttrigger': 'a5'}
# A trigger counts as pulled past this axis value. Released, SDL reports -1 on some drivers and 0 on others (or 0
# until the trigger first moves), fully pulled 1; 0.3 is well past both rests.
TRIGGER_PULLED = 0.3

# Movement control settings (universal for all joysticks)
JOYSTICK_MOVEMENT = {
    'forward_backward_axis': 1,      # axis[1]: -1 = forward, +1 = backward
    'left_right_axis': 0,             # axis[0]: -1 = left, +1 = right
    'analog_mode': True,              # Analog stride control enabled
}

# =============================================================================
# JOYSTICK HELPER FUNCTIONS
# =============================================================================

def check_joystick_compatible(joystick):
    """
    Check if the connected joystick is compatible.
    Returns True if joystick is recognized OR meets minimum requirements.

    Args:
        joystick: pygame.joystick.Joystick object

    Returns:
        bool: True if joystick is compatible, False otherwise
    """
    if joystick is None or JOYSTICK_CONFIG is None:
        return False

    joystick_name = joystick.get_name()
    num_axes = joystick.get_numaxes()
    num_buttons = joystick.get_numbuttons()

    # Check if joystick is in our recognized list
    if joystick_name in JOYSTICK_CONFIG['controllers']:
        Q8Logger.debug(f"Recognized joystick: '{joystick_name}'")
        return True

    # Fall back to minimum requirements check
    required_axes = JOYSTICK_CONFIG['requirements']['min_axes']
    required_buttons = JOYSTICK_CONFIG['requirements']['min_buttons']

    if num_axes < required_axes or num_buttons < required_buttons:
        Q8Logger.warning(f"Joystick '{joystick_name}' does not meet requirements.")
        Q8Logger.warning(f"  Required: {required_axes} axes, {required_buttons} buttons")
        Q8Logger.warning(f"  Found: {num_axes} axes, {num_buttons} buttons")
        return False

    Q8Logger.debug(f"Joystick '{joystick_name}' meets minimum requirements (generic mode)")
    return True


def get_joystick_mapping(joystick):
    """
    Get the button/axis mapping for a specific joystick using two-layer lookup.

    Layer 1: Action → Physical Position (e.g., 'greet' → 'top')
    Layer 2: Physical Position → Button Number (e.g., 'top' → 2 for Joycon, 0 for GPDWIN)

    Buttons named by SDL ('a', 'rightshoulder') take this pad's numbers from SDL's
    game controller mapping. A pad SDL knows but the config does not list gets the
    'Game controller' layout; any other one that meets the minimum requirements
    falls back to the Generic Controller mapping.

    Args:
        joystick: pygame.joystick.Joystick object

    Returns:
        dict: Joystick mapping with structure:
            {
                'name': str,
                'axes': dict,
                'buttons': dict,      # Physical position → button number
                'actions': dict,      # Action → button number (resolved), Q8 legs
                'per_leg_actions': dict,  # the same for legs with a per-leg model
                'labels': dict,       # Button number → its name on the pad ('A', 'RB', 'Btn 4')
                'recognized': bool
            }
        None if joystick not supported or config not loaded
    """
    if joystick is None or JOYSTICK_CONFIG is None:
        return None

    joystick_name = joystick.get_name()
    controllers = JOYSTICK_CONFIG['controllers']
    sdl = sdl_mapping(joystick)

    # Check if we have a config for this specific controller
    if joystick_name in controllers:
        controller_config, recognized = controllers[joystick_name], True
    elif sdl:
        controller_config, recognized = controllers['Game controller'], True
    elif 'Generic Controller' in controllers:
        # Fall back to Generic Controller mapping for unrecognized controllers
        controller_config, recognized = controllers['Generic Controller'], False
    else:
        return None

    # Buttons and axes given by SDL name become this pad's numbers.
    def number(entry, kind):
        if isinstance(entry, int):
            return entry
        source = sdl.get(entry, '') if sdl else XINPUT_NUMBERS.get(entry, '')
        return int(source[1:]) if source[:1] == kind and source[1:].isdigit() else None

    buttons, labels = {}, {}
    for position, entry in controller_config['buttons'].items():
        button = number(entry, 'b')
        if button is not None:
            buttons[position] = button
            labels[button] = PAD_LABELS.get(entry, f'Btn {button}')
    axes = dict(controller_config['axes'])
    for axis in ('horizontal', 'vertical'):
        axes[axis] = number(axes[axis], 'a')
        if axes[axis] is None:
            Q8Logger.warning(f"Joystick '{joystick_name}': no {axis} axis for the left stick")
            return None
    # The right stick and the triggers: optional, tilting and turning the head on the pad are off without them.
    for axis in ('tilt_horizontal', 'tilt_vertical', 'head_left', 'head_right'):
        if axis in axes:
            axes[axis] = number(axes[axis], 'a')

    # Build action-to-button mapping using two-layer lookup
    def actions(mapping):
        return {action: buttons[position] for action, position in mapping.items() if position in buttons}

    return {
        'name': joystick_name,
        'axes': axes,
        'buttons': buttons,                       # Physical position mapping
        'actions': actions(JOYSTICK_CONFIG['action_mapping']),  # Logical action mapping
        'per_leg_actions': actions(JOYSTICK_CONFIG['per_leg_action_mapping']),
        'labels': labels,                         # Button number -> its name on the pad
        'recognized': recognized
    }


def sdl_mapping(joystick):
    """SDL's game controller mapping for this pad ({'a': 'b0', 'leftx': 'a0', ...}),
    or {} when SDL does not know the pad or pygame lacks the controller module."""
    try:
        from pygame._sdl2 import controller
        controller.init()
        if not controller.is_controller(joystick.get_id()):
            return {}
        pad = controller.Controller.from_joystick(joystick)
        try:
            return pad.get_mapping()
        finally:
            pad.quit()      # the joystick itself stays open
    except (ImportError, AttributeError, RuntimeError, pygame.error):
        return {}


def action_labels(mapping, per_leg):
    """Action -> the name of its button on the pad, for the controls panel."""
    if not mapping:
        return {}
    labels = mapping.get('labels', {})
    actions = mapping.get('per_leg_actions' if per_leg else 'actions', {})
    return {action: labels.get(button, f'Btn {button}') for action, button in actions.items()}


def apply_deadzone(value, deadzone):
    """
    Apply deadzone to joystick axis value.

    Args:
        value: float, axis value
        deadzone: float, deadzone threshold

    Returns:
        float: 0.0 if within deadzone, otherwise original value
    """
    return 0.0 if abs(value) < deadzone else value


def get_joystick_direction(axis0, axis1, analog_mode=False):
    """
    Determine movement direction from joystick axes.
    Returns recognized command strings matching trajectory names.

    NOTE: axis0 is left/right, axis1 is forward/backward

    Mapping scheme (analog mode):
    - Straight: abs(a[0]) < 0.25 → 'f' or 'b'
    - Moderate turn: 0.25 <= abs(a[0]) < 0.6 → 'fl_0.75', 'fr_0.75', 'bl_0.75', 'br_0.75'
    - Strong turn: 0.6 <= abs(a[0]) < 0.85 → 'fl_0.5', 'fr_0.5', 'bl_0.5', 'br_0.5'
    - Full left/right: abs(a[0]) >= 0.85 and abs(a[1]) <= 0.4 → 'l', 'r'

    Args:
        axis0: float, left/right axis value (negative = left, positive = right)
        axis1: float, forward/backward axis value (negative = forward, positive = backward)
        analog_mode: bool, if True returns command strings, else simple directions

    Returns:
        str: Command string ('f', 'b', 'l', 'r', 'fl_0.75', 'fl_0.5', etc.) or None
    """
    if not analog_mode:
        # Binary mode: simple 4-direction control
        if axis1 < 0:
            return 'f'  # Forward
        elif axis1 > 0:
            return 'b'  # Backward
        elif axis0 < 0:
            return 'l'  # Left turn
        elif axis0 > 0:
            return 'r'  # Right turn
        else:
            return None
    else:
        # Analog mode: returns command strings matching trajectory names
        # Check for no input
        if axis0 == 0 and axis1 == 0:
            return None

        abs_a0 = abs(axis0)
        abs_a1 = abs(axis1)

        # Full turn mode: high horizontal, low vertical (tightened window)
        if abs_a0 >= 0.85 and abs_a1 <= 0.4:
            # Only very extreme positions are pure left/right
            return 'l' if axis0 < 0 else 'r'

        # Forward/backward with turning
        if abs_a1 > abs_a0:  # Forward/backward dominant
            base_dir = 'f' if axis1 < 0 else 'b'
            turn_dir = 'l' if axis0 < 0 else 'r'

            # Determine turn intensity (expanded 0.5 window)
            if abs_a0 < 0.25:  # Straight movement
                return base_dir
            elif abs_a0 < 0.6:  # Moderate turn (75% stride)
                return f"{base_dir}{turn_dir}_0.75"
            else:  # Strong turn (50% stride) - now abs_a0 >= 0.6
                return f"{base_dir}{turn_dir}_0.5"
        else:
            # Turning is dominant - use full turn mode
            return 'l' if axis0 < 0 else 'r'
