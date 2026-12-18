'''
Written by yufeng.wu0902@gmail.com

This is the latest control script for Q8bot (using ESPNow). Run this script
in your laptop with an ESP32C3 connected and control the robot via keyboard.

At startup the fitted leg design is detected before anything moves (see
leg_detection.py), unless it is given with --legs.
'''

import time
import threading
import pygame
import sys
import argparse
import os
from espnow import q8_espnow, parse_values, decode_reply
from helpers import XiaoPortFinder, Q8Logger
from gait_manager import GaitManager
from routine_generator import show_range, greet
from input_handler import InputHandler, detect_and_init_joystick
from sitting_pose import SittingPose
from rearing_pose import RearingPose
from control_panel import ControlPanel, WINDOW_SIZE
from control_config import KEYBOARD_MAPPING
import eth_theme as eth
from leg_calibration import LegCalibration, CONFIRM, FAILED, HOLD, PICK
from leg_designs import LEG_DESIGNS, design_for
from leg_detection import LegDetector, head_limits, save_last_design
from head_control import HeadControl
from squro_gait import TABLE_P_GAIN, SquroTrot, standing_positions
from imu_walk import ImuWalk, STOP_WAIT_S
from recovery import HIGH_JUMP_FILE, HIGH_JUMP_P_GAIN, JUMP_FILE, REAR_FILE, RecoveryTable
from stand_up import StandUp, FULL_PWM, model_angles
import robot_view
from startup_flow import StartupFlow
from symmetry_calibration import SymmetryCalibration
import joint_trim

# Pygame config
SPEED = 200
res = 0.2

# Jumps on the per-leg legs: key action -> (table file, P gains it may play at, title).
JUMPS = {'jump': (JUMP_FILE, (TABLE_P_GAIN,), 'Jump'),
         'high_jump': (HIGH_JUMP_FILE, (HIGH_JUMP_P_GAIN,), 'High jump (P gain 800)')}

# Actions that drive a gait or a single-model pose. They stay off for leg
# designs whose hind legs follow their own model (see LegDesign.supports_gaits).
GAIT_ACTIONS = ('reset', 'recover', 'jump', 'switch_gait', 'record', 'show_range', 'greet')

# The right stick tilts the standing body (imu_walk.py): pushed this far it starts a tilt, once per push, and only
# once the legs have stood still this long (a stopped trot eases them to the standing pose first).
TILT_START = 0.3
TILT_SETTLE_S = 0.5
# Stand-up stages in which a motion is under way: switched-on 3D control waits for them to end.
MOVING_STAGES = ('measuring', 'capping', 'gaining', 'rising', 'recovering', 'lowering', 'checking')

# Helper Functions
def move_xy(x, y, dur = 0, deg = True):
    """Move robot legs to specific x,y position."""
    q1, q2, success = leg.ik_solve(x, y, deg, 1)
    q8.move_mirror([q1, q2], dur)
    return success

# Parse command-line arguments
parser = argparse.ArgumentParser(description='RatBot control script')
parser.add_argument('com_port', nargs='?', help='COM port for ESP32C3 (optional, auto-detect if not provided)')
parser.add_argument('--debug', action='store_true', help='Enable debug logging')
parser.add_argument('--legs', choices=sorted(k for k, d in LEG_DESIGNS.items() if d.available),
                    help='Skip leg detection and use this fitted design')
args = parser.parse_args()

# Initialize logger
log = Q8Logger(debug=args.debug)

# Flags for main loop
movement = False
exit = False
record = False
request = "none"

# Find a serial port and connect
if args.com_port:
    # User provided a COM port
    com_port = args.com_port
    if not XiaoPortFinder.validate(com_port):
        log.error(f"{com_port} is not an ESP32C3 or does not exist.")
        sys.exit(1)
else:
    # Auto-detect COM port
    com_port = XiaoPortFinder.find()
    if com_port is None:
        log.error("No ESP32C3 controller device found.")
        sys.exit(1)

# Start pygame instance. The controller keeps driving the robot while another
# window has the focus (by default SDL ignores it then, on macOS too).
os.environ.setdefault('SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS', '1')
pygame.init()
window = pygame.display.set_mode(WINDOW_SIZE)
pygame.display.set_caption('RatBot - Gaits and poses')
clock = pygame.time.Clock()

# Set up pygame surface for logger
Q8Logger.set_pygame_surface(window)

# Detect and initialize input device (joystick or keyboard)
use_joystick, joystick, joystick_mapping = detect_and_init_joystick()
input_handler = InputHandler(use_joystick, joystick, joystick_mapping)

# Resolve images for both source runs and PyInstaller executables.
def get_resource_path(relative_path):
    """Get absolute path to resource, works for dev and for PyInstaller"""
    try:
        # PyInstaller creates a temp folder and stores path in _MEIPASS
        base_path = sys._MEIPASS
    except Exception:
        # Running in development mode
        base_path = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    return os.path.join(base_path, relative_path)

control_panel = ControlPanel(get_resource_path(os.path.join('docs', 'poses')),
                             use_joystick, joystick_mapping)

q8 = q8_espnow(com_port)
# The 3D model view shows every leg command as it goes out.
q8.add_listener(control_panel.robot_command)
view_problem_logged = False
tilt_ready, still_since = True, 0.0
calibration = LegCalibration(q8)
symmetry = SymmetryCalibration(q8)
head = HeadControl(q8)
imu_walk = ImuWalk(q8)

def load_design(design, remember=True):
    """Make ``design`` the fitted one: solver, gaits, poses, pictures. No motion."""
    global fitted_design, leg, sitting_pose, rearing_pose, gait_manager, gait_names, pos_x, pos_y, stand_up, trot
    global recovery, rearing, jumps
    leg = design.solver()
    gait_names = list(design.gaits.keys())
    manager = GaitManager(leg, design.gaits)
    if not manager.load_gait(gait_names[0]):
        log.error(f"{design.title}: could not generate gait {gait_names[0]}.")
        return False
    fitted_design = design
    gait_manager = manager
    sitting_pose = SittingPose(leg, q8, targets=design.sitting)
    rearing_pose = RearingPose(leg, q8, waypoints=design.rearing)
    pos_x, pos_y = design.gaits[gait_names[0]][1], design.gaits[gait_names[0]][2]
    stand_up = None if design.supports_gaits else StandUp(design, q8)
    trot = None
    recovery = rearing = None
    jumps = {}
    if design.per_leg:
        try:
            trot = SquroTrot(design)
            for reason in trot.refused:
                log.warning(f"Learned gait left out: {reason}")
            for warning in trot.turn_warnings:
                log.warning(f"Turning (A/D, Q/E): {warning}.")
        except ValueError as error:
            log.error(f"Trot disabled: {error}")
        try:
            recovery = RecoveryTable(design)
        except (OSError, ValueError, KeyError) as error:
            log.warning(f"Getting up after a fall (F) disabled: {error}")
        try:
            rearing = RecoveryTable(design, REAR_FILE)
            if rearing.hold is None:
                raise ValueError(f'{REAR_FILE} has no hold frame')
        except (OSError, ValueError, KeyError) as error:
            log.warning(f"Rearing (U) disabled: {error}")
        for action, (filename, gains, title) in JUMPS.items():
            try:
                jumps[action] = RecoveryTable(design, filename, p_gains=gains)
            except (OSError, ValueError, KeyError) as error:
                key = pygame.key.name(KEYBOARD_MAPPING['actions'][action]).upper()
                log.warning(f"{title} ({key}) disabled: {error}")
    control_panel.set_design(design.key)
    input_handler.per_leg = not design.supports_gaits      # the controller's button layout
    calibration.fitted_key = design.key
    if remember:
        save_last_design(design.key)
    return True

def begin_operation(design):
    """Start a session with the fitted design. Only the Q8 legs move here."""
    if not load_design(design):
        sys.exit(1)
    if design.supports_gaits:
        q8.set_output_cap(FULL_PWM)    # whatever cap the servos still hold must not carry over
        q8.enable_torque()
        move_xy(pos_x, pos_y, 1000)
        time.sleep(2)
        log.info('Controls ready. G: switch gait. P: sit / stand. U: rear / lower.')
    else:
        # Torque stays off: the legs are released until the user stands it up.
        log.info(f'{design.title} legs. Set the robot down on its feet, then press T to stand up.')
        q8.query_trim()                 # the symmetry calibration the robot keeps, if any (reply: TAG_TRIM)
        if not robot_view.available():
            log.info('Install mujoco (pip install mujoco) to see the 3D model instead of the schematic.')

def refit(design):
    """After leg calibration: the new design is held at its mounting pose."""
    if not load_design(design):
        return
    if design.supports_gaits:
        q8.set_output_cap(FULL_PWM)
        move_xy(pos_x, pos_y, 1000)
    else:
        stand_up.hold(design.mount_positions())    # restores full output itself
        control_panel.robot_measured(design.mount_positions())    # what the 3D view shows
    log.info(f"{design.title} legs fitted.")

def advance_calibration():
    """Enter steps through the picker and then the calibration stages."""
    stage = calibration.stage
    if stage == PICK:
        if calibration.choose():
            log.info(f"Calibrating {calibration.chosen().title} legs.")
        else:
            log.info(calibration.error)
    elif stage in (CONFIRM, FAILED):
        if calibration.confirm():
            log.info("Driving to the mounting pose. Keep hands clear.")
        else:
            log.error(calibration.error)
    elif stage == HOLD:
        design = calibration.chosen()
        calibration.finish()
        refit(design)

def resume_imu_walk():
    """3D control is switched on but stopped (imu_walk.py): stand the robot up again when torque went off on it, and
    start walking again once it stands. Returns what it did (ImuWalk.resume)."""
    busy = stand_up.stage in MOVING_STAGES or (trot is not None and trot.walking)
    step = imu_walk.resume(standing=stand_up.stage == 'standing', busy=busy)
    if step == 'stand':
        # Torque is off on the robot (it restarted, or a lost link switched it off). The GUI follows, so the
        # stand-up reads the legs where they lie and arms them afresh, as T from lying.
        q8.disable_torque()
        stand_up.release()
        stand_up.toggle()
        log.info("3D control: standing the robot up again.")
    return step

def open_symmetry():
    """O: the symmetry calibration (symmetry_calibration.py), for legs with their own hind model."""
    if not fitted_design.per_leg:
        log.info(f"The symmetry calibration is for the biomimetic legs; not for {fitted_design.title} legs.")
    elif (imu_walk.engaged or imu_walk.on or (trot is not None and trot.walking) or
            stand_up.stage in MOVING_STAGES + ('reared',)):
        log.info("Finish the current motion (and switch 3D control off) before the symmetry calibration.")
    else:
        symmetry.open(fitted_design)
        log.info("Symmetry calibration: lift the robot so all four legs hang free, then press Enter. "
                 "The legs are released first.")

def symmetry_keys(events):
    """The symmetry calibration owns Enter and Backspace while it is open."""
    for event in events:
        if event.type != pygame.KEYDOWN:
            continue
        starting = symmetry.stage in ('confirm', 'failed')
        if event.key in (pygame.K_RETURN, pygame.K_KP_ENTER):
            symmetry.enter()
        elif event.key == pygame.K_BACKSPACE and starting:
            symmetry.clear()
        else:
            continue
        if starting:
            stand_up.release()          # torque went off: T reads the legs afresh afterwards

def calibration_keys(events):
    """Calibration owns the arrow keys and Enter while it is open."""
    for event in events:
        if event.type != pygame.KEYDOWN:
            continue
        if event.key in (pygame.K_UP, pygame.K_LEFT):
            calibration.move_cursor(-1)
        elif event.key in (pygame.K_DOWN, pygame.K_RIGHT):
            calibration.move_cursor(1)
        elif event.key in (pygame.K_RETURN, pygame.K_KP_ENTER):
            advance_calibration()

def drain():
    """Every reply waiting on the serial line: (tagged replies, other lines)."""
    replies, lines = [], []
    try:
        while q8.serialHandler.in_waiting > 0:
            raw = q8.serialHandler.readline()
            values = parse_values(raw)
            reply = decode_reply(values) if values else None
            if reply:
                replies.append(reply)
            else:
                lines.append(raw.decode('utf-8').strip().split())
    except (ValueError, UnicodeError, TypeError):
        log.debug("Data reading failed. Continuing...")
    return replies, lines

# The trot's frames go out from their own thread, on time: the learned and
# turning gaits need one every 5 ms, and a redraw of the window can block the
# loop for 30 ms or more (a slow display's flip). With the frames sent from the
# loop, the turn on the spot only twitched in place on the robot. The loop
# holds loop_lock except while it sleeps and redraws, so the thread never
# sends between the loop's own commands, nor while it changes the trot.
loop_lock = threading.Lock()
stop_streaming = threading.Event()

def stream_trot():
    while not stop_streaming.wait(0.001):
        with loop_lock:
            imu_walk.tick()             # 3D control: the stick, every 20 ms
            if trot is None or stand_up is None or not trot.walking:
                continue
            step = trot.tick()
            if not step:
                continue
            frame = q8.limit(step[0])       # inside the symmetry calibration's gait range
            if q8.move_all(frame, step[1], False):
                stand_up.set_commanded(frame)
            else:
                home, ease = trot.stop()
                q8.move_all(q8.limit(home), ease, False)
                log.error("Could not send a trot frame; stopped.")

sys.setswitchinterval(0.001)        # the thread waits at most this long for Python
loop_lock.acquire()
streamer = threading.Thread(target=stream_trot, name='trot frames', daemon=True)
streamer.start()

startup = None
if args.legs:
    begin_operation(design_for(args.legs))
else:
    # Placeholders until detection settles the design; nothing is armed.
    load_design(design_for('Q8'), remember=False)
    startup = StartupFlow(LegDetector(q8), log)
    startup.begin()
    log.info('Leg detection: lift the robot so the legs hang free, then press Enter.')

while True:
    loop_lock.release()
    clock.tick(SPEED)
    loop_lock.acquire()
    events = pygame.event.get()

    if startup is not None and startup.active:
        replies, _ = drain()
        quit_requested = startup.handle(events, replies)
        if quit_requested or any(event.type == pygame.QUIT for event in events):
            break
        startup.update()
        if not startup.active:
            detector = startup.detector
            if detector.telemetry and 19 in detector.telemetry['servos']:
                head_now = detector.telemetry['servos'][19]
                if head_now['responding']:
                    head.set_present(head_now['deg'])
            limits = head_limits(detector.head) if detector.head else None
            if limits:
                head.set_limits(limits)
                log.info(f"Head limits measured: {limits[0]:+.0f} to {limits[1]:+.0f} deg.")
            elif detector.head:
                log.warning("Head sweeps gave no usable limits; keeping the previous ones.")
            begin_operation(startup.chosen)
            continue
        window.fill(eth.BACKGROUND)
        control_panel.draw(window, gait_manager.current_gait, sitting_pose, startup=startup)
        Q8Logger.render_pygame_messages()
        pygame.display.flip()
        continue

    escape_pressed = any(event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE
                         for event in events)
    # While calibration is open Esc cancels it instead of quitting, so a leg
    # swap can be abandoned without dropping torque mid-sequence.
    if calibration.active and escape_pressed:
        calibration.cancel()
        log.info("Leg calibration cancelled.")
        escape_pressed = False
    if symmetry.active and escape_pressed:
        symmetry.cancel()
        escape_pressed = False
    if (any(event.type == pygame.QUIT for event in events) or escape_pressed
            or (not calibration.active and not symmetry.active
                and input_handler.button_pressed_once('exit', events))):
        break

    control_panel.handle_mouse(events)
    calibration.update()
    symmetry.update()
    if not calibration.active:
        # Head: arrows (or the pad's triggers) turn it inside its collision
        # limits, Down centres it. In 3D control too: the robot takes head
        # commands between its leg frames (firmware from 2026-12-14 on).
        if input_handler.keyboard_action_pressed_once('swap_head', events):
            head.swap_direction()
            log.info("Head left/right swapped.")
        centre_head = input_handler.keyboard_action_pressed_once('centre_head', events)
        head.update(input_handler.head_direction(), centre_head)
    if calibration.active:
        calibration_keys(events)
    elif symmetry.active:
        symmetry_keys(events)
    elif input_handler.keyboard_action_pressed_once('symmetry', events):
        open_symmetry()
    elif input_handler.keyboard_action_pressed_once('change_legs', events):
        if (sitting_pose.blocks_movement() or rearing_pose.blocks_movement() or imu_walk.engaged or imu_walk.on or
                (stand_up is not None and stand_up.stage in ('measuring', 'capping', 'gaining', 'rising',
                                                              'recovering', 'lowering'))):
            log.info("Finish the current pose before changing legs.")
        else:
            gait_manager.stop()
            movement = False
            calibration.open_picker()

    transition_error = rearing_pose.update()
    if transition_error:
        log.error(transition_error)

    # Consume both keys every frame so holding either never repeats a toggle.
    # Each also takes its controller button (control_config.py).
    sit_pressed = input_handler.pressed_once('sit', events)
    rear_pressed = input_handler.pressed_once('rear', events)
    stand_pressed = input_handler.pressed_once('stand', events)
    get_up_pressed = input_handler.pressed_once('get_up', events)
    jump_pressed = [a for a in JUMPS if input_handler.pressed_once(a, events)]
    jump_pressed = jump_pressed[0] if jump_pressed else None
    imu_pressed = input_handler.pressed_once('imu_walk', events)
    if stand_up is not None and sit_pressed:
        log.info(f"Sitting is not enabled for {fitted_design.title} legs yet.")
    rear_table_pressed = rear_pressed and stand_up is not None and not calibration.active and not symmetry.active
    if calibration.active or stand_up is not None:
        sit_pressed = rear_pressed = False
    if rear_pressed:
        if sitting_pose.blocks_movement():
            log.info('Press P to stand before rearing.')
        else:
            try:
                toggle = rearing_pose.retry_lowering if rearing_pose.failed else rearing_pose.toggle
                if toggle(pos_x, pos_y):
                    if record:
                        q8.finish_recording()
                    record = False
                    gait_manager.stop()
                    movement = False
                    log.info('Rearing pose' if rearing_pose.active else 'Lowering to gait position')
                else:
                    log.error('Could not send rearing/lowering pose')
            except ValueError as error:
                log.error(str(error))
    elif sit_pressed and rearing_pose.blocks_movement():
        log.info('Press U to lower before sitting.')
    elif sit_pressed:
        try:
            if sitting_pose.toggle(pos_x, pos_y):
                if record:
                    q8.finish_recording()
                record = False
                gait_manager.stop()
                movement = False
                log.info("Sitting pose" if sitting_pose.active else "Returning to gait position")
            else:
                log.error("Could not send sitting/standing pose")
        except ValueError as error:
            log.error(str(error))

    # Clear screen and render logger messages
    loop_lock.release()
    window.fill(eth.BACKGROUND)
    if stand_up is not None:
        display_pose = symmetry.over(stand_up) if symmetry.active else stand_up
    else:
        display_pose = rearing_pose if rearing_pose.blocks_movement() else sitting_pose
    control_panel.draw(window, gait_manager.current_gait, display_pose, calibration,
                       head=head, trot=trot, imu_walk=imu_walk)
    Q8Logger.render_pygame_messages()  # Draw logger on top
    pygame.display.flip()
    loop_lock.acquire()
    view = control_panel.robot_view
    if view is not None and view.error and not view_problem_logged:
        log.warning(f"3D model view stopped ({view.error}); showing the schematic.")
        view_problem_logged = True

    if calibration.blocks_movement():
        # Torque holds the mounting pose; nothing else may command the joints.
        pass
    elif symmetry.blocks_movement():
        # The symmetry calibration drives and sweeps the legs; nothing else may command them.
        pass
    elif stand_up is not None and (imu_walk.engaged or imu_pressed):
        # 3D control (I): the IMU walking policy on the robot drives the legs.
        # The frame thread sends it the stick (imu_walk.py); nothing else moves
        # the legs until the robot reports it has stopped.
        if imu_walk.engaged:
            # The steering knob, while the mouse holds it, else the stick (or W/A/S/D).
            knob = control_panel.knob.value
            imu_walk.stick = knob if knob is not None else input_handler.stick()
            imu_walk.tilt = input_handler.right_stick()
            if imu_walk.tilting:
                # Tilting from standing: anything else levels the body and hands the legs back first.
                other = stand_pressed or get_up_pressed or rear_table_pressed or jump_pressed or imu_pressed
                if imu_walk.wanted and (other or input_handler.is_movement_input()):
                    imu_walk.stop()
                    if other:
                        log.info("Levelling the body first; press again.")
            elif imu_pressed and (imu_walk.wanted or imu_walk.on):
                imu_walk.switch_off()
                log.info("3D control off: slowing to a stop.")
            elif imu_walk.wanted and (stand_pressed or get_up_pressed or rear_table_pressed or jump_pressed):
                log.info("Press I to switch 3D control off first.")
        elif imu_walk.on:
            imu_walk.switch_off()
            log.info("3D control off.")
        elif trot is not None and trot.walking:
            log.info("Release the walking keys before starting 3D control.")
        elif stand_up.stage == 'standing':
            imu_walk.switch_on()
            log.info("3D control: starting. It stays on until I again, also when the robot stops by itself.")
        else:
            imu_walk.check_imu()
            log.info("Reading the IMU. Stand up first (T) to walk with 3D control.")
    elif stand_up is not None:
        # Legs with a per-leg model: stand up / lie down, the slow test trot
        # while standing, and battery. Everything single-model stays off.
        if imu_walk.on and resume_imu_walk() == 'start':
            # Walking again from now on: the robot drives the legs, so this frame's buttons start nothing else.
            stand_pressed = get_up_pressed = rear_table_pressed = jump_pressed = None
        # Switched on, the sticks belong to 3D control: no trot and no tilt from standing while it waits.
        moving_input = input_handler.is_movement_input() and not imu_walk.on
        switch_pressed = input_handler.pressed_once('switch_gait', events)
        tilt_stick = 0.0 if imu_walk.on else max(abs(v) for v in input_handler.right_stick())
        tilt_ready = tilt_ready or tilt_stick <= TILT_START
        if moving_input or (trot is not None and trot.walking) or stand_up.stage != 'standing':
            still_since = time.monotonic()
        if trot is not None and trot.walking and not moving_input:
            home, ease = trot.stop()
            home = q8.limit(home)
            q8.move_all(home, ease, False)
            stand_up.set_commanded(home)
        if stand_pressed:
            if trot is not None and trot.walking:
                log.info("Release the walking keys before lying down.")
            elif stand_up.stage == 'reared':
                log.info("Press U to come down first.")
            elif stand_up.toggle():
                log.info("Standing up..." if stand_up.stage == 'measuring' else "Lying down...")
        elif get_up_pressed:
            if recovery is None:
                log.info("Getting up is not available: its table did not load (see the log).")
            elif stand_up.stage not in ('released', 'crouched', 'failed', 'standing', 'reared'):
                log.info("Wait for the current motion to finish.")
            else:
                if trot is not None and trot.walking:
                    trot.stop()                 # the legs are read and armed where they are
                stand_up.get_up(recovery)
                log.info(f"Getting up ({recovery.duration_s:.1f} s): keep hands clear of the legs.")
        elif rear_table_pressed:
            if rearing is None:
                log.info("Rearing is not available: its table did not load (see the log).")
            elif stand_up.stage not in ('standing', 'reared'):
                log.info("Stand up first (T), then press U to rear.")
            elif trot is not None and trot.walking:
                log.info("Release the walking keys before rearing.")
            elif stand_up.stage == 'standing':
                if stand_up.rear(rearing):
                    log.info(f"Rearing up ({(rearing.hold + 1) * rearing.frame_ms / 1000:.1f} s) onto the hind "
                             f"feet and tail; press U again to come down.")
            elif stand_up.rear(rearing):
                log.info(f"Coming down ({(len(rearing.frames) - rearing.hold) * rearing.frame_ms / 1000:.1f} s) "
                         f"onto all four feet.")
        elif jump_pressed:
            table, title = jumps.get(jump_pressed), JUMPS[jump_pressed][2]
            if table is None:
                log.info(f"{title} is not available: its table did not load (see the log).")
            elif stand_up.stage == 'reared':
                log.info("Press U to come down first.")
            elif stand_up.stage != 'standing':
                log.info("Stand up first (T), then jump.")
            elif trot is not None and trot.walking:
                log.info("Release the walking keys before jumping.")
            elif stand_up.jump(table):
                log.info(f"{title} ({table.duration_s:.1f} s): keep hands clear.")
        elif moving_input:
            if trot is None or stand_up.stage != 'standing':
                if not movement:
                    log.info("Stand up first: press T." if trot is not None
                             else f"Walking is not available for {fitted_design.title} legs.")
                movement = True
            else:
                direction = input_handler.get_movement_direction()
                if direction:
                    trot.start_movement(direction)      # stream_trot sends its frames
        elif tilt_ready and tilt_stick > TILT_START:
            tilt_ready = False
            if stand_up.stage != 'standing':
                log.info("Stand up first (A / T), then tilt the body with the right stick.")
            elif time.monotonic() - still_since > TILT_SETTLE_S:
                imu_walk.tilt = input_handler.right_stick()
                imu_walk.start(tilt=True)           # the robot tilts the body (firmware bodyTilt.h)
            else:
                tilt_ready = True                   # the legs are still settling: try again next frame
        elif switch_pressed and trot is not None:
            if trot.switch_gait():
                gait = trot.profile
                log.info(f"Gait: {gait.title}, {gait.stride:g} mm stride, {gait.cycle_s:.2f} s cycle, "
                         f"~{gait.speed:.0f} mm/s.")
                for warning in getattr(gait, 'warnings', ()):
                    log.warning(f"{gait.title.capitalize()}: {warning}.")
            else:
                log.info("Stop walking before switching gait.")
        elif input_handler.is_action_pressed('battery'):
            q8.check_battery()
            request = "battery"
            time.sleep(0.2)
        elif any(input_handler.is_action_pressed(action) for action in GAIT_ACTIONS
                 if action not in ('switch_gait', 'jump')):
            if not movement:
                log.info(f"That action is not enabled for {fitted_design.title} legs yet.")
            movement = True
        else:
            movement = False
        stand_up.update()
    elif sitting_pose.blocks_movement() or rearing_pose.blocks_movement():
        # Keep the static pose; battery checks and exit remain available.
        if input_handler.is_action_pressed('battery'):
            q8.check_battery()
            request = "battery"
            time.sleep(0.2)
    elif movement:
        # Get requested direction from input handler
        requested_direction = input_handler.get_movement_direction()

        if requested_direction:
            # Start or switch movement direction
            if gait_manager.start_movement(requested_direction):
                # Execute current trajectory
                pos = gait_manager.tick()
                if pos:
                    q8.move_all(pos, 0, record)
            else:
                # Failed to start movement
                movement = False
        else:
            # No movement input - transition to idle
            move_xy(pos_x, pos_y, 0)
            q8.finish_recording()
            record = False
            gait_manager.stop()
            movement = False
    else:
        # Check for movement input
        if input_handler.is_movement_input():
            movement = True
        # Check action inputs using generalized interface
        elif input_handler.is_action_pressed('reset'):
            log.info("Gait Reset")
            move_xy(pos_x, pos_y, 500)
            time.sleep(0.2)
        elif input_handler.is_action_pressed('recover'):
            log.info("Recovering servos: clearing faults and re-enabling torque")
            q8.send_recover()
            time.sleep(2)
            move_xy(pos_x, pos_y, 1000)
        elif input_handler.is_action_pressed('jump'):
            log.info("Jump")
            q8.send_jump()
            time.sleep(5)
            move_xy(pos_x, pos_y, 500)
        elif input_handler.is_action_pressed('switch_gait'):
            # Cycle to next gait
            gait_names.append(gait_names.pop(0))
            new_gait = gait_names[0]

            # Load new gait
            if gait_manager.load_gait(new_gait):
                # Update position to match new gait
                pos_x, pos_y = fitted_design.gaits[new_gait][1], fitted_design.gaits[new_gait][2]
                move_xy(pos_x, pos_y, 500)
                log.info(f"Switched to {new_gait}")
            else:
                log.error(f"Failed to load gait: {new_gait}")
                gait_names.insert(0, gait_names.pop())  # Revert gait change
            time.sleep(0.2)
        elif input_handler.is_action_pressed('battery'):
            q8.check_battery()
            request = "battery"
            time.sleep(0.2)
        elif input_handler.is_action_pressed('record'):
            log.debug("Record next movement")
            record = True
            request = "data"
            time.sleep(0.2)
        elif input_handler.is_action_pressed('show_range'):
            log.info("Show Range")
            show_range(q8)
            time.sleep(0.2)
        elif input_handler.is_action_pressed('greet'):
            log.info("Greet")
            greet(q8)
            move_xy(pos_x, pos_y, 1000)  # Return to rest position
            time.sleep(0.2)
        elif input_handler.is_action_pressed('exit'):
            break

    # Drain replies while sitting as well as while operating a gait.
    replies, lines = drain()
    for reply in replies:
        outcome = imu_walk.feed(reply)
        if outcome == 'stopped':
            # The robot handed the legs back, treading in place: ease to the standing pose.
            home = q8.limit(trot.home if trot is not None else standing_positions(fitted_design))
            q8.move_all(home, 500, False)
            stand_up.set_commanded(home)
        elif outcome == 'fell':
            # Tipped over: the legs go limp instead of fighting the fall or getting up by themselves. T (or F)
            # stands the robot up again, and switched-on 3D control then walks on.
            q8.disable_torque()
            stand_up.release()
        if (reply['kind'] == 'telemetry' and fitted_design.per_leg and not q8.torque_on and
                all(reply['servos'].get(11 + i, {}).get('responding') for i in range(8))):
            # Released legs: the 3D view shows where they actually are.
            control_panel.robot_measured(model_angles(
                fitted_design, [reply['servos'][11 + i]['deg'] for i in range(8)]))
        calibration.feed(reply)
        if symmetry.active:
            symmetry.feed(reply)
        elif reply['kind'] == 'trim':
            # The calibration the robot keeps (asked at the start): its range clamps the GUI's gait frames.
            q8.gait_limits = list(zip(reply['low'], reply['high'])) if reply['calibrated'] else None
            if reply['calibrated']:
                log.info(f"Symmetry calibration in use: {joint_trim.describe(reply)}.")
        if stand_up is not None:
            stand_up.feed(reply)
        elif reply['kind'] == 'cap' and reply['confirmed'] != 0xFF:
            log.error("Not every leg servo confirmed full output; press X to recover the servos.")
    for line in calibration.reports() + (stand_up.reports() if stand_up is not None else []):
        log.error(line)
    for level, text in imu_walk.messages + symmetry.messages:
        getattr(log, level)(text)
    imu_walk.messages.clear()
    symmetry.messages.clear()
    for raw_data in lines:
        if request == "battery" and raw_data and raw_data[0].isdigit():
            log.info(f"Battery: {int(raw_data[0])}%")
            request = "none"

if imu_walk.engaged:
    # Let 3D control slow to a stop before torque goes off.
    imu_walk.switch_off()
    deadline = time.monotonic() + STOP_WAIT_S
    while imu_walk.engaged and time.monotonic() < deadline:
        loop_lock.release()             # the frame thread keeps sending the stop
        time.sleep(0.02)
        loop_lock.acquire()
        for reply in drain()[0]:
            imu_walk.feed(reply)
stop_streaming.set()
loop_lock.release()
streamer.join()
if startup is not None and startup.stage == 'detecting':
    q8.abort_probe()
q8.disable_torque()
control_panel.close()
if joystick:
    joystick.quit()
pygame.quit()
