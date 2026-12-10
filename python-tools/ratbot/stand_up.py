"""Stand-up and lie-down for the biomimetic (SQuRo) legs.

Unpowered, a SQuRo robot cannot lie on its belly: with the feet under the hips
the front elbows reach the floor at about 27.7 mm below the servo axes, just
below the 26.1 mm belly plate, so it comes to rest on its feet and elbows.
Standing up therefore starts from wherever the legs are, as measured by
telemetry, and moves every foot along a straight line to its standing position
(squro_gait.STAND_*: the height the robot walks at, feet at the stride
centres), so the body rises as the feet slide under it. Lying down reverses that to a crouch with
the belly about 8 mm off the floor.

Before anything moves the whole path is checked, per leg and per waypoint:
inverse kinematics stays on the leg's own branch (elbow behind on the front,
knee forward on the hind), no joint steps more than 12 deg between waypoints,
no linkage approaches a change point, and no elbow or knee is pushed further
into the floor than it started. The legs use full servo output throughout:
before torque comes on, and before lying down, every leg servo must confirm the
full output cap.

Every motion ends with the servos read back once they settle: a joint further
short of its goal than the servos sag under the body's weight fails the motion
as well. Any failure is diagnosed (servo_health) - the robot
or a servo not answering, a servo fault, a joint without the torque to get
there, or a start pose the motion cannot begin from - and the diagnosis is
shown on screen and logged.

F gets the robot up after a fall (recovery.py): the legs are read as for T,
torque comes on at that pose, every joint eases straight to the get-up motion's
first frame (own branch and clear of the change points all the way), the motion
plays by the clock, and from its last frame, the CAD stance, the robot rises to
the standing pose as after T. The GUI does not read the IMU, so it cannot see
whether the robot got up: the read-back only shows that every joint got where it was sent.

U rears from standing (recovery.REAR_FILE): the legs ease from the pose they
hold to the table's first frame, play it up to its hold frame and stay there,
read back ('reared'). U again plays the rest, back to the standing pose.

J and K jump from standing (recovery.JUMP_FILE, HIGH_JUMP_FILE): the legs ease to
the table's first frame, it plays, and from its last frame, the CAD stance, the
robot rises to the standing pose as after F. K's table was made for P gain 800:
before anything moves every leg servo must confirm that gain (firmware special
command 12), and after the last frame the default, 400, is set and confirmed
again before the rise. A failure sets 400 as well, and the firmware itself goes
back to 400 whenever torque goes off.

After a restart the robot's board sends one boot reply with the reason. A
restart during a motion stops it with a power diagnosis: the jumps' push makes
the supply collapse and the board restart (measured on the robot), and the
servos lose power with it. One within RESTART_WINDOW_S after a failure becomes
that failure's diagnosis, since a lost reply is often the restart itself.
"""

import math
import time
from collections import deque

from leg_detection import near_change_point
from servo_health import Diagnosis, board_restarted, check, intermittent, no_answer
from squro_gait import LEGS, STAND_DEPTH, STAND_REACH_FRONT, STAND_REACH_HIND, TABLE_P_GAIN, TABLE_SEND_MS

FULL_PWM = 885             # Goal PWM, 100 % duty
CROUCH_DEPTH = 34.0        # ground below the servo axes when crouched
STEPS = 24
STEP_MS = 50
SETTLE_S = 0.3             # after the last waypoint, before the read-back
# The servos hold position with P control only (firmware P gain 400, no I
# term), so a joint carrying the body settles short of its goal: up to 20 deg
# on a front shoulder standing, on the robot. Further short than this, a joint
# is blocked or out of torque.
SAG_TOLERANCE = 25.0
MAX_STEP_DEG = 12.0
MIN_CLEARANCE = 2.0        # mm between elbow/knee and the floor
START_TOLERANCE = 5.0      # deg between a measured joint and its IK solution
REPLY_TIMEOUT = 1.5
RESTART_WINDOW_S = 5.0     # a boot reply this soon after a failure explains it


def _ids(ids):
    return ', '.join(str(i) for i in ids)


def model_angles(design, present_deg):
    """Readings with whole turns removed, so each sits near its mounting angle."""
    mounts = design.mount_positions()
    return [p - 360.0 * round((p - m) / 360.0) for p, m in zip(present_deg, mounts)]


def _clearance(solver, q1, q2):
    """Floor (at this leg's own contact depth) minus the elbow/knee depth, mm."""
    pivots = solver.pivots(q1, q2)
    return pivots['F'][1] + solver.contact_radius - pivots['E'][1]


def plan_motion(design, start, depth, reach=(0.0, 0.0)):
    """Waypoints moving every foot straight to its stance x at ``depth``,
    shifted by ``reach`` (front feet forward, hind feet back; mm).

    Returns (waypoints, None) or (None, reason). ``start`` is the 8 joint
    angles in model terms (see model_angles).
    """
    solvers = design.leg_solvers()
    feet, targets = [], []
    for leg, solver in enumerate(solvers):
        q1, q2 = start[leg * 2], start[leg * 2 + 1]
        foot = solver.pivots(q1, q2)['F']
        a1, a2, ok = solver.ik_solve(*foot)
        if not ok or abs(a1 - q1) > START_TOLERANCE or abs(a2 - q2) > START_TOLERANCE:
            return None, f'{("FL", "FR", "BL", "BR")[leg]} is folded the other way; set it by hand'
        feet.append(foot)
        shift = reach[0] if leg < 2 else -reach[1]
        targets.append((solver.spec.stance[0] + shift, depth - solver.contact_radius))
    previous = list(start)
    first_clearance = [_clearance(s, start[i * 2], start[i * 2 + 1]) for i, s in enumerate(solvers)]
    waypoints = []
    for step in range(1, STEPS + 1):
        t = step / STEPS
        positions = []
        for leg, solver in enumerate(solvers):
            (x0, y0), (x1, y1) = feet[leg], targets[leg]
            q1, q2, ok = solver.ik_solve(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t)
            name = ('FL', 'FR', 'BL', 'BR')[leg]
            if not ok:
                return None, f'{name} cannot reach its path'
            q1, q2 = float(q1), float(q2)
            if (abs(q1 - previous[leg * 2]) > MAX_STEP_DEG or
                    abs(q2 - previous[leg * 2 + 1]) > MAX_STEP_DEG):
                return None, f'{name} would jump between waypoints'
            if near_change_point(solver, q1, q2):
                return None, f'{name} would pass a linkage change point'
            if _clearance(solver, q1, q2) < min(first_clearance[leg], MIN_CLEARANCE) - 1.0:
                return None, f'{name} would push its elbow or knee into the floor'
            positions += [q1, q2]
        previous = positions
        waypoints.append(positions)
    return waypoints, None


def plan_ease(design, start, goal):
    """Waypoints moving every joint straight from ``start`` to ``goal`` (model
    terms), at most MAX_STEP_DEG a step, each leg on its own branch and clear
    of the change points throughout. Returns (waypoints, None) or (None, reason)."""
    solvers = design.leg_solvers()
    steps = max(1, math.ceil(max(abs(g - s) for s, g in zip(start, goal)) / MAX_STEP_DEG))
    waypoints = []
    for step in range(steps + 1):
        positions = list(goal) if step == steps else [s + (g - s) * step / steps for s, g in zip(start, goal)]
        for leg, solver in enumerate(solvers):
            q1, q2 = positions[leg * 2: leg * 2 + 2]
            a1, a2, ok = solver.ik_solve(*solver.pivots(q1, q2)['F'])
            name = LEGS[leg]
            tolerance = START_TOLERANCE if step == 0 else 0.5
            if not ok or abs(a1 - q1) > tolerance or abs(a2 - q2) > tolerance:
                return None, (f'{name} is folded the other way; set it by hand' if step == 0
                              else f'{name} would leave its own branch')
            if near_change_point(solver, q1, q2):
                return None, f'{name} would pass a linkage change point'
        if step:
            waypoints.append(positions)
    return waypoints, None


class StandUp:
    """Non-blocking stand-up / lie-down, driven like the other static poses."""

    POSE_NAME = 'STANDING'

    def __init__(self, design, robot, clock=time.monotonic):
        self.design = design
        self.robot = robot
        self.clock = clock
        self.stage = 'released'
        self.error = None
        self.active = False            # True while standing (picture follows)
        self._steps = deque()
        self._until = 0.0
        self._deadline = 0.0
        self._commanded = None
        self._start = None
        self._after_cap = None
        self._after_check = None
        self._armed = False            # torque is on: positions can be checked
        self.diagnosis = None          # servo_health.Diagnosis once failed and checked
        self._diagnosing = False
        self._reports = []
        self._table = None             # recovery.RecoveryTable while getting up (F) or rearing (U)
        self._frames = None            # the part of it being played
        self._end = 'stand'            # after the frames: 'stand' (rise to the standing pose) or 'reared'
        self._doing = 'Getting up'
        self._then = None              # 'recovering' once the ease to its first frame is sent
        self._t0 = 0.0
        self._frame = -1
        self._sent = -math.inf
        self._gain = TABLE_P_GAIN      # servo P gain last asked of the robot
        self._after_gain = None
        self._gain_answered = False    # the robot has answered a P gain command
        self._failed_at = -math.inf
        self._failed_doing = None      # what was running when it failed (see _activity)

    # --- control ---------------------------------------------------------
    def toggle(self):
        """T: stand up from rest, or lie down from standing."""
        if self.stage in ('released', 'crouched', 'failed'):
            self._table = None
            self._doing = 'Standing up'
            self._measure()
            return True
        if self.stage == 'standing':
            self._doing = 'Lying down'
            waypoints, error = plan_motion(self.design, self._commanded, CROUCH_DEPTH)
            if error:
                return self._fail(error, Diagnosis('pose', error, 'Stand the robot up again '
                                                   '(T), then lie it down.'))
            self._steps = deque(waypoints)
            self._request_cap(FULL_PWM, then='lowering')
            return True
        return False

    def get_up(self, table):
        """F: play ``table`` (recovery.RecoveryTable) from wherever the robot
        lies, then stand. The legs are read first, as for T: after a fall they
        are wherever the fall left them."""
        if self.stage not in ('released', 'crouched', 'failed', 'standing', 'reared'):
            return False
        self._table, self._frames, self._end, self._doing = table, table.frames, 'stand', 'Getting up'
        self._measure()
        return True

    def rear(self, table):
        """U: from standing, play ``table`` (recovery.RecoveryTable with a hold
        frame) up to its hold frame and stay there; from 'reared', play the rest
        and stand. Torque is on and the pose known, so nothing is read first."""
        if self.stage == 'standing':
            frames, end, self._doing = table.frames[:table.hold + 1], 'reared', 'Rearing up'
        elif self.stage == 'reared':
            frames, end, self._doing = table.frames[table.hold:], 'stand', 'Coming down'
        else:
            return False
        waypoints, error = plan_ease(self.design, self._commanded, frames[0])
        if error:
            return self._fail(error, Diagnosis('pose', error, 'Lie the robot down (T), stand it up, then press U.'))
        self._table, self._frames, self._end = table, frames, end
        self._steps, self._then = deque(waypoints), 'recovering'
        self.stage, self.active, self._until = 'rising', False, self.clock()
        return True

    def jump(self, table):
        """J/K: from standing, ease to ``table``'s first frame (recovery.RecoveryTable),
        play it and rise to the standing pose again. A table made for another
        P gain plays at that gain, confirmed by every leg servo first."""
        if self.stage != 'standing':
            return False
        waypoints, error = plan_ease(self.design, self._commanded, table.frames[0])
        if error:
            return self._fail(error, Diagnosis('pose', error, 'Lie the robot down (T), stand it up, then jump.'))
        self._table, self._frames, self._end, self._doing = table, table.frames, 'stand', 'Jumping'
        self._steps, self._then, self.active = deque(waypoints), 'recovering', False
        if table.p_gain != self._gain:
            self._request_gain(table.p_gain, then='rising')
        else:
            self.stage, self._until = 'rising', self.clock()
        return True

    def hold(self, positions):
        """Adopt a pose the robot is already holding under torque (after calibration).

        The servos keep whatever output cap was last applied, so full output is
        requested first: it counts as standing, and the trot may run, only once
        every leg servo has confirmed it.
        """
        self._commanded = list(positions)
        self._steps.clear()
        self.active = True
        self.error = None
        self.diagnosis = None
        self._armed = True
        self._request_cap(FULL_PWM, then='standing')

    def set_commanded(self, positions):
        """Record the pose last sent by another driver (the trot) while standing."""
        self._commanded = list(positions)

    def feed(self, reply):
        """Take a robot reply; returns the reason if it stopped the sequence."""
        if reply['kind'] == 'boot':
            return self._board_restarted(reply)
        if reply['kind'] == 'gain':
            self._gain_answered = True
        if reply['kind'] == 'telemetry' and self.stage == 'measuring':
            return self._begin_rise(reply)
        elif reply['kind'] == 'telemetry' and self.stage == 'checking':
            problem = check(reply, self._commanded, tolerance=SAG_TOLERANCE)
            if problem:
                return self._fail(f'the robot did not reach its {self._after_check} pose', problem)
            self.stage = self._after_check
            self.active = self.stage == 'standing'
        elif reply['kind'] == 'telemetry' and self._diagnosing:
            self._diagnosing = False
            self._diagnosed(check(reply, self._commanded if self._armed else None,
                                  tolerance=SAG_TOLERANCE) or intermittent(self.error))
        elif reply['kind'] == 'cap' and self.stage == 'capping':
            if reply['confirmed'] != 0xFF:
                missing = [11 + i for i in range(8) if not reply['confirmed'] & (1 << i)]
                return self._fail(f'servo ID {_ids(missing)} did not confirm the output cap')
            if self._after_cap == 'arm':
                self.robot.arm(self._start)
                self._armed = True
                self._commanded = list(self._start)
                self.stage = 'rising'
            elif self._after_cap == 'lowering':
                self.stage = 'lowering'
            elif self._after_cap == 'standing':
                self.stage = 'standing'
                self.active = True
                return
            self._until = self.clock()
        elif reply['kind'] == 'gain' and self.stage == 'gaining':
            if reply['gain'] != self._gain or reply['confirmed'] != 0xFF:
                missing = [11 + i for i in range(8) if not reply['confirmed'] & (1 << i)]
                return self._fail(f'servo ID {_ids(missing)} did not confirm P gain {self._gain}' if missing
                                  else f'the robot holds P gain {reply["gain"]}, not {self._gain}')
            self.stage, self._until = self._after_gain, self.clock()

    def update(self):
        now = self.clock()
        if self.stage == 'gaining' and now > self._deadline:
            if self._gain_answered:
                action = ('The robot answered it earlier, so its firmware has the command: a reply '
                          'was lost or the robot restarted. Press T to stand up again.')
            else:
                action = ('The high jump (K) needs the robot firmware from this branch (special '
                          'command 12): flash it, or check the link.')
            return self._fail(f'the robot did not confirm P gain {self._gain}', Diagnosis(
                'communication', 'no reply to the P gain command', action))
        if self.stage in ('measuring', 'capping', 'checking') and now > self._deadline:
            return self._fail('no reply from the robot', no_answer())
        if self._diagnosing and now > self._deadline:
            self._diagnosing = False
            self._diagnosed(no_answer())
        if self.stage == 'recovering':
            return self._play(now)
        if self.stage not in ('rising', 'lowering') or now < self._until:
            return None
        if self._steps:
            positions = self._steps.popleft()
            if not self.robot.move_all(positions, STEP_MS, False):
                return self._fail('could not send a waypoint', Diagnosis(
                    'communication', 'the controller did not take a command',
                    'Check that the controller dongle is plugged in, then press T.'))
            self._commanded = positions
            self._until = now + STEP_MS / 1000.0
            if not self._steps and self._then != 'recovering':
                self._until += SETTLE_S        # loaded joints are still catching up
            return None
        if self._then == 'recovering':
            # At the get-up motion's first frame: play it from here.
            self._then = None
            self.stage = 'recovering'
            self._t0, self._frame, self._sent = now, -1, -math.inf
            return self._play(now)
        # Every waypoint sent: read the servos back before calling it done.
        # Full output was confirmed before torque came on.
        self._after_check = 'standing' if self.stage == 'rising' else 'crouched'
        self.stage = 'checking'
        self.robot.request_telemetry()
        self._deadline = now + REPLY_TIMEOUT
        return None

    def reports(self):
        """Lines for the log since the last call: failures, then their diagnoses."""
        reports, self._reports = self._reports, []
        return reports

    # --- helpers ---------------------------------------------------------
    def _measure(self):
        self.error = None
        self.diagnosis = None
        self._diagnosing = False
        self.robot.request_telemetry()
        self.stage = 'measuring'
        self._deadline = self.clock() + REPLY_TIMEOUT

    def _play(self, now):
        """Send the get-up frame the clock has reached (move time 0, as the
        learned gaits); after the last one, rise to the standing pose."""
        frames = self._frames
        index = int((now - self._t0) * 1000.0 / self._table.frame_ms)
        if index >= len(frames) and self._end == 'reared':
            # Holding the last frame: read the servos back once the body has
            # settled on the hind feet, as after every motion.
            if now - self._t0 < len(frames) * self._table.frame_ms / 1000.0 + SETTLE_S:
                return None
            self._table = None
            self._after_check, self.stage = 'reared', 'checking'
            self.robot.request_telemetry()
            self._deadline = now + REPLY_TIMEOUT
            return None
        if index >= len(frames):
            self._table = None
            waypoints, error = plan_motion(self.design, frames[-1], STAND_DEPTH,
                                           (STAND_REACH_FRONT, STAND_REACH_HIND))
            if error:
                return self._fail(error, Diagnosis('pose', error, 'Press F to try again.'))
            self._steps = deque(waypoints)
            if self._gain != TABLE_P_GAIN:
                self._request_gain(TABLE_P_GAIN, then='rising')     # back to the default before the rise
                return None
            self.stage = 'rising'
            self._until = now
            return None
        if index == self._frame or now - self._sent < TABLE_SEND_MS / 1000.0:
            return None
        if not self.robot.move_all(frames[index], 0, False):
            return self._fail('could not send a frame', Diagnosis(
                'communication', 'the controller did not take a command',
                'Check that the controller dongle is plugged in, then press F.'))
        self._frame, self._sent, self._commanded = index, now, frames[index]
        return None

    def _begin_rise(self, telemetry):
        problem = check(telemetry)
        if problem:
            return self._fail(problem.detail, problem)
        servos = telemetry['servos']
        present = [servos[11 + i]['deg'] for i in range(8)]
        start = model_angles(self.design, present)
        if self._table is not None:
            waypoints, error = plan_ease(self.design, start, self._frames[0])
            again = 'Turn that leg by hand back to its usual pose, then press F.'
            self._then = 'recovering'
        else:
            waypoints, error = plan_motion(self.design, start, STAND_DEPTH,
                                           (STAND_REACH_FRONT, STAND_REACH_HIND))
            again = 'Fold that leg by hand into its usual resting pose, then press T.'
        if error:
            return self._fail(error, Diagnosis('pose', error, again))
        # Commands follow each servo's own turn, so nothing spins a revolution.
        self.robot.set_turn_offsets(present, start)
        self._start = start
        self._steps = deque(waypoints)
        self._request_cap(FULL_PWM, then='arm')

    def _request_cap(self, pwm, then):
        self.robot.set_output_cap(pwm)
        self.stage = 'capping'
        self._after_cap = then
        self._deadline = self.clock() + REPLY_TIMEOUT

    def _request_gain(self, gain, then):
        self.robot.set_p_gain(gain)
        self._gain = gain
        self.stage = 'gaining'
        self._after_gain = then
        self._deadline = self.clock() + REPLY_TIMEOUT

    def _activity(self):
        """What the robot was doing, as 'jumping', 'standing up', ...; None while it held a pose."""
        if self.stage in ('released', 'failed', 'standing', 'crouched', 'reared'):
            return None
        return self._doing.lower()

    def _board_restarted(self, boot):
        """The robot's board restarted: whatever it did stopped part-way, and
        the servos may have lost power with it."""
        if self.stage == 'released':
            return None
        if self.stage == 'failed':
            if self.clock() - self._failed_at < RESTART_WINDOW_S:
                self._diagnosing = False
                self._diagnosed(board_restarted(boot, self._failed_doing))
            return None
        return self._fail(f"the robot's board restarted ({boot['reason_text']})",
                          board_restarted(boot, self._activity()))

    def _fail(self, reason, diagnosis=None):
        """Stop. Without a diagnosis, read the servos back for one."""
        self._failed_doing = self._activity()
        self._failed_at = self.clock()
        self.stage = 'failed'
        self.error = reason
        self._steps.clear()
        self._table = self._then = None
        if self._gain != TABLE_P_GAIN:
            # Unconfirmed: the firmware also goes back to the default when torque goes off.
            self.robot.set_p_gain(TABLE_P_GAIN)
            self._gain = TABLE_P_GAIN
        self._reports.append(f'Stand-up stopped: {reason}.')
        if diagnosis is None:
            self._diagnosing = True
            self.robot.request_telemetry()
            self._deadline = self.clock() + REPLY_TIMEOUT
        else:
            self._diagnosed(diagnosis)
        return reason

    def _diagnosed(self, diagnosis):
        self.diagnosis = diagnosis
        self._reports.append(diagnosis.text())

    # --- presentation ----------------------------------------------------
    def blocks_movement(self):
        return self.stage not in ('released',)

    def label(self):
        return {
            'released': 'T: Stand up  |  F: Get up after a fall  |  Legs released  |  Esc: Exit',
            'measuring': 'Reading joint angles...',
            'capping': 'Setting servo output...',
            'gaining': f'Setting servo P gain {self._gain}...  |  Esc: Exit and release torque',
            'rising': (f'{self._doing}...' if self._then else 'Standing up...') + '  |  Esc: Exit and release torque',
            'recovering': f'{self._doing}...  |  Esc: Exit and release torque',
            'standing': 'T: Lie down  |  U: Rear  |  J/K: Jump  |  F: Get up  |  STANDING  |  Esc: Exit and release torque',
            'reared': 'U: Come down  |  REARED - holding  |  Esc: Exit and release torque',
            'lowering': 'Lying down...  |  Esc: Exit and release torque',
            'crouched': 'T: Stand up  |  F: Get up  |  CROUCHED - holding  |  Esc: Exit and release torque',
            'checking': 'Checking that every joint got there...',
            'failed': ('Stopped - checking the servos...' if self._diagnosing else
                       f'T: Retry  |  {self.diagnosis.title if self.diagnosis else self.error}'
                       f'  |  Esc: Exit'),
        }[self.stage]
