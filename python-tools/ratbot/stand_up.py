"""Stand-up and lie-down for the biomimetic (SQuRo) legs.

Lying down, the robot rests on its 26.1 mm belly plate with every foot just
clear of the floor (TUCK_DEPTH), so the servos carry nothing. Standing up,
from there or from wherever released legs came to rest:

1. Tuck: every foot moves to its push position (PUSH_X) just above the floor.
   The body settles onto the belly, so the legs move unloaded.
2. Push: the feet go straight down to the walking height (STAND_DEPTH), so the
   body rises without any foot sliding. The front feet stay 16 mm behind their
   standing position and the hind feet 6 mm ahead of theirs: with the body
   low, a front foot further forward would put its elbow on the floor first,
   a hind foot further back its knee.
3. Step: FL with BR, then FR with BL, lift 10 mm and step out to the standing
   stance (squro_gait.STAND_*: the height the robot walks at, feet at the
   stride centres), one trot step each.
4. Hold: after the push and after each step the joints are read back and their
   goals nudged until every joint is within 3 deg of its target.

Lying down steps the feet in again, then lowers the body straight down onto
the belly.

Why the feet never slide under load, and why the hold: the XL330's position
loop is proportional only, so a loaded joint sags until its position error
alone drives the torque it needs, about 13 mA of current per degree. The
earlier stand-up moved every foot in a straight line from rest to the stance,
sliding the front and hind feet 21 mm apart while they carried the body; the
floor's friction then held the legs pressed against each other. On the robot
(2026-12-04) that ended with joints 10 to 20 deg short of the stance while
drawing at most 360 mA, a quarter of the servos' stall current, and the
read-back reported too little torque. This sequence stood up, from released
legs and from lying down, to within 3 deg of the stance, the servos drawing at
most about 140 mA once held.

The hold is an integral loop closed through telemetry. A joint within
HOLD_DEADBAND is left alone, and a joint drawing HOLD_MAX_MA is not pushed
harder: with four feet on the floor the legs form a closed chain, and pushing
on a joint that cannot move without the others only presses the legs against
each other. A hold moves on once every joint still out of tolerance is wedged
so, or after HOLD_TRIES corrections; the next step lifts and resets a wedged
leg. A leg drops its corrections when it lifts, as it carries nothing in the
air. The others stay on the goals until another driver (the trot) takes over,
and fade out while the body is lowered onto the belly.

Before anything moves the whole path is checked, per leg and per waypoint:
inverse kinematics stays on the leg's own branch (elbow behind on the front,
knee forward on the hind), no joint steps more than 12 deg between waypoints,
no linkage approaches a change point, and no elbow or knee is pushed further
into the floor than it started. The legs use full servo output throughout:
before torque comes on, and before lying down, every leg servo must confirm the
full output cap.

Every motion ends with the servos read back: a joint far short of its goal
fails the motion as well. Any failure is diagnosed (servo_health) - the robot
or a servo not answering, a servo fault, a joint without the torque to get
there, or a start pose the motion cannot begin from - and the diagnosis is
shown on screen and logged.
"""

import math
import time
from collections import deque

from leg_detection import near_change_point, wrap
from servo_health import Diagnosis, check, intermittent, no_answer
from squro_gait import STAND_DEPTH, STAND_REACH_FRONT, STAND_REACH_HIND

FULL_PWM = 885             # Goal PWM, 100 % duty
TUCK_DEPTH = 25.0          # ground below the servo axes lying down: belly down, feet 1 mm up
PUSH_X = (30.0, -14.0)     # front and hind foot x while pushing up or lowering (leg frame, mm)
STEP_LIFT = 10.0           # mm a foot lifts stepping between the push and standing stances
TUCK_MIN_STEPS = 4         # the tuck takes a waypoint per 6 deg of joint travel, at least these
PUSH_STEPS = 24
STEP_FRAMES = 6
STEP_MS = 100
MAX_STEP_DEG = 12.0
MIN_CLEARANCE = 2.0        # mm between elbow/knee and the floor
START_TOLERANCE = 5.0      # deg between a measured joint and its IK solution
REPLY_TIMEOUT = 1.5
HOLD_TOLERANCE = 3.0       # deg: every joint this close to its target ends a hold
HOLD_DEADBAND = 1.5        # deg: a joint this close is left alone
HOLD_GAIN = 0.5            # share of a joint's error added to its goal per correction
HOLD_MAX_CHANGE = 6.0      # deg one correction may move a goal
HOLD_MAX_OFFSET = 25.0     # deg a goal may sit past its target
HOLD_MAX_MA = 400          # a joint drawing this much is not pushed harder
HOLD_TRIES = 10            # corrections before a hold moves on
HOLD_MS = 150              # from one correction to the next read-back
LEGS = ('FL', 'FR', 'BL', 'BR')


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


def _feet(solvers, positions):
    return [s.pivots(*positions[i * 2: i * 2 + 2])['F'] for i, s in enumerate(solvers)]


def _stance(solvers, xs, depth):
    """Foot references: front feet at xs[0], hind at xs[1], the ground ``depth`` below the axes."""
    return [(xs[0] if leg < 2 else xs[1], depth - s.contact_radius) for leg, s in enumerate(solvers)]


def _standing(solvers):
    return _stance(solvers, (solvers[0].spec.stance[0] + STAND_REACH_FRONT,
                             solvers[2].spec.stance[0] - STAND_REACH_HIND), STAND_DEPTH)


def _line(start, end, frames):
    """Every foot on a straight line from start to end."""
    return [[(x0 + (x1 - x0) * k / frames, y0 + (y1 - y0) * k / frames)
             for (x0, y0), (x1, y1) in zip(start, end)] for k in range(1, frames + 1)]


def _step(start, end, legs):
    """``legs`` step from start to end on a sine-shaped lift; the others stand."""
    path = []
    for k in range(1, STEP_FRAMES + 1):
        t = k / STEP_FRAMES
        lift = STEP_LIFT * math.sin(math.pi * t)
        path.append([(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t - lift) if leg in legs else (x0, y0)
                     for leg, ((x0, y0), (x1, y1)) in enumerate(zip(start, end))])
    return path


def lying_positions(design):
    """The pose lying down: belly on the floor, every foot just clear of it."""
    positions = []
    for solver, foot in zip(design.leg_solvers(), _stance(design.leg_solvers(), PUSH_X, TUCK_DEPTH)):
        q1, q2, ok = solver.ik_solve(*foot)
        if not ok:
            raise ValueError(f'{solver.spec.name} leg cannot reach its lying position')
        positions += [float(q1), float(q2)]
    return positions


class _Plan:
    """Phases of one motion, each foot path checked as it is turned into joints."""

    def __init__(self, design, start):
        self.solvers = design.leg_solvers()
        self.previous = list(start)
        self.lowest = [min(_clearance(s, *start[i * 2: i * 2 + 2]), MIN_CLEARANCE) - 1.0
                       for i, s in enumerate(self.solvers)]
        self.phases = []

    def move(self, name, path, kind='move', lifted=()):
        waypoints = []
        for feet in path:
            positions = []
            for leg, (solver, foot) in enumerate(zip(self.solvers, feet)):
                q1, q2, ok = solver.ik_solve(*foot)
                if not ok:
                    raise ValueError(f'{LEGS[leg]} cannot reach its path')
                q1, q2 = float(q1), float(q2)
                if (abs(q1 - self.previous[leg * 2]) > MAX_STEP_DEG or
                        abs(q2 - self.previous[leg * 2 + 1]) > MAX_STEP_DEG):
                    raise ValueError(f'{LEGS[leg]} would jump between waypoints')
                if near_change_point(solver, q1, q2):
                    raise ValueError(f'{LEGS[leg]} would pass a linkage change point')
                if _clearance(solver, q1, q2) < self.lowest[leg]:
                    raise ValueError(f'{LEGS[leg]} would push its elbow or knee into the floor')
                positions += [q1, q2]
            self.previous = positions
            waypoints.append(positions)
        self.phases.append((kind, name, waypoints, tuple(lifted)))

    def hold(self):
        self.phases.append(('hold', 'holding', list(self.previous), ()))


def _check_branch(solvers, start):
    for leg, solver in enumerate(solvers):
        q1, q2 = start[leg * 2], start[leg * 2 + 1]
        a1, a2, ok = solver.ik_solve(*solver.pivots(q1, q2)['F'])
        if not ok or abs(a1 - q1) > START_TOLERANCE or abs(a2 - q2) > START_TOLERANCE:
            return f'{LEGS[leg]} is folded the other way; set it by hand'
    return None


def plan_rise(design, start):
    """Phases from ``start`` to the standing pose: tuck, push, then a step per
    diagonal pair, each followed by a hold.

    Returns (phases, None) or (None, reason). ``start`` is the 8 joint angles
    in model terms (see model_angles). A phase is (kind, name, value, lifted):
    'move' with its waypoints, or 'hold' with the pose to settle on; ``lifted``
    are the legs a step lifts, whose corrections it drops.
    """
    plan = _Plan(design, start)
    error = _check_branch(plan.solvers, start)
    if error:
        return None, error
    tuck = _stance(plan.solvers, PUSH_X, TUCK_DEPTH)
    top = _stance(plan.solvers, PUSH_X, STAND_DEPTH)
    stand = _standing(plan.solvers)
    half = [stand[leg] if leg in (0, 3) else top[leg] for leg in range(4)]
    # Half the largest joint step a waypoint may take, so a straight foot line
    # that turns a joint unevenly still passes the check.
    turn = max(abs(a - b) for a, b in zip(start, lying_positions(design)))
    try:
        plan.move('tucking', _line(_feet(plan.solvers, start), tuck,
                                   max(TUCK_MIN_STEPS, math.ceil(turn / (MAX_STEP_DEG / 2)))))
        plan.move('pushing up', _line(tuck, top, PUSH_STEPS))
        plan.hold()
        plan.move('stepping', _step(top, half, (0, 3)), lifted=(0, 3))
        plan.hold()
        plan.move('stepping', _step(half, stand, (1, 2)), lifted=(1, 2))
        plan.hold()
    except ValueError as error:
        return None, str(error)
    return plan.phases, None


def plan_lower(design, start):
    """Phases from ``start`` (standing) onto the belly: a step per diagonal pair
    to the push stance, each followed by a hold, then straight down. The
    corrections fade out over the last ('lower') phase.

    Returns (phases, None) or (None, reason), as plan_rise.
    """
    plan = _Plan(design, start)
    feet = _feet(plan.solvers, start)
    top = _stance(plan.solvers, PUSH_X, STAND_DEPTH)
    half = [top[leg] if leg in (0, 3) else feet[leg] for leg in range(4)]
    try:
        plan.move('stepping', _step(feet, half, (0, 3)), lifted=(0, 3))
        plan.hold()
        plan.move('stepping', _step(half, top, (1, 2)), lifted=(1, 2))
        plan.hold()
        plan.move('lowering', _line(top, _stance(plan.solvers, PUSH_X, TUCK_DEPTH), PUSH_STEPS),
                  kind='lower')
    except ValueError as error:
        return None, str(error)
    return plan.phases, None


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
        self._phases = deque()
        self._phase = None             # name of the phase being played
        self._steps = deque()          # its waypoints still to send
        self._fade = None              # (offsets, waypoints) while they fade out
        self._target = None            # the pose a hold settles on
        self._offsets = [0.0] * 8      # added to every goal: what each joint sags
        self._tries = 0
        self._waiting = False          # a hold's read-back is on its way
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

    # --- control ---------------------------------------------------------
    def toggle(self):
        """T: stand up from rest, or lie down from standing."""
        if self.stage in ('released', 'mounted', 'crouched', 'failed'):
            self.error = None
            self.diagnosis = None
            self._diagnosing = False
            self.robot.request_telemetry()
            self.stage = 'measuring'
            self._deadline = self.clock() + REPLY_TIMEOUT
            return True
        if self.stage == 'standing':
            phases, error = plan_lower(self.design, self._commanded)
            if error:
                return self._fail(error, Diagnosis('pose', error, 'Stand the robot up again '
                                                   '(T), then lie it down.'))
            self._phases = deque(phases)
            self._request_cap(FULL_PWM, then='lowering')
            return True
        return False

    def hold(self, positions):
        """Adopt a pose the robot is already holding under torque (after calibration).

        Keep holding the mounting pose until T plans a rise to the gait stance.
        """
        self._commanded = list(positions)
        self._clear()
        self.active = True
        self.error = None
        self.diagnosis = None
        self._armed = True
        self._request_cap(FULL_PWM, then='mounted')

    def set_commanded(self, positions):
        """Record the pose last sent by another driver (the trot) while standing.

        It sends its frames as they are, so the hold's corrections are gone.
        """
        self._commanded = list(positions)
        self._offsets = [0.0] * 8

    def feed(self, reply):
        """Take a robot reply; returns the reason if it stopped the sequence."""
        if reply['kind'] == 'telemetry' and self.stage == 'measuring':
            return self._begin_rise(reply)
        elif reply['kind'] == 'telemetry' and self.stage == 'checking':
            problem = check(reply, self._commanded)
            if problem:
                return self._fail(f'the robot did not reach its {self._after_check} pose', problem)
            self.stage = self._after_check
            self.active = self.stage == 'standing'
        elif reply['kind'] == 'telemetry' and self._waiting:
            self._waiting = False
            return self._correct(reply)
        elif reply['kind'] == 'telemetry' and self._diagnosing:
            self._diagnosing = False
            self._diagnosed(check(reply, self._commanded if self._armed else None)
                            or intermittent(self.error))
        elif reply['kind'] == 'cap' and self.stage == 'capping':
            if reply['pwm'] != FULL_PWM:
                return self._fail('robot reported a different output cap')
            if reply['confirmed'] != 0xFF:
                missing = [11 + i for i in range(8) if not reply['confirmed'] & (1 << i)]
                return self._fail(f'servo ID {_ids(missing)} did not confirm the output cap')
            if self._after_cap == 'arm':
                if not self.robot.arm(self._start):
                    return self._fail('could not arm the measured pose', no_answer())
                self._armed = True
                self._commanded = list(self._start)
                self.stage = 'rising'
            elif self._after_cap == 'lowering':
                self.stage = 'lowering'
            elif self._after_cap == 'mounted':
                self.stage = 'mounted'
                self.active = True
                return
            self._until = self.clock()

    def update(self):
        now = self.clock()
        if self.stage in ('measuring', 'capping', 'checking') and now > self._deadline:
            return self._fail('no reply from the robot', no_answer())
        if self._waiting and now > self._deadline:
            return self._fail('no reply from the robot', no_answer())
        if self._diagnosing and now > self._deadline:
            self._diagnosing = False
            self._diagnosed(no_answer())
        if self.stage not in ('rising', 'lowering') or self._waiting or now < self._until:
            return None
        if self._steps:
            positions = self._steps.popleft()
            if self._fade:
                start, frames = self._fade
                self._offsets = [o * len(self._steps) / frames for o in start]
            if not self._send(positions):
                return self.error
            self._commanded = positions
            self._until = now + STEP_MS / 1000.0
        elif self._target is not None:
            # Holding: read the joints back before the next correction.
            self.robot.request_telemetry()
            self._waiting = True
            self._deadline = now + REPLY_TIMEOUT
        elif self._phases:
            kind, self._phase, value, lifted = self._phases.popleft()
            # A lifted leg carries nothing: its corrections would only
            # misplace the foot it puts down.
            for leg in lifted:
                self._offsets[leg * 2: leg * 2 + 2] = [0.0, 0.0]
            if kind == 'hold':
                self._target, self._tries = value, 0
            else:
                self._steps = deque(value)
                self._fade = (list(self._offsets), len(value)) if kind == 'lower' else None
        else:
            # Every phase played: read the servos back before calling it done.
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
    def _begin_rise(self, telemetry):
        problem = check(telemetry)
        if problem:
            return self._fail(problem.detail, problem)
        servos = telemetry['servos']
        present = [servos[11 + i]['deg'] for i in range(8)]
        start = model_angles(self.design, present)
        phases, error = plan_rise(self.design, start)
        if error:
            return self._fail(error, Diagnosis(
                'pose', error, 'Fold that leg by hand into its usual resting pose, then press T.'))
        # Commands follow each servo's own turn, so nothing spins a revolution.
        self.robot.set_turn_offsets(present, start)
        self._start = start
        self._clear()
        self._phases = deque(phases)
        self._request_cap(FULL_PWM, then='arm')

    def _correct(self, telemetry):
        """One step of a hold: settled, out of tries, or nudge the goals."""
        problem = check(telemetry)
        if problem:
            return self._fail(f'a servo stopped answering while {self._phase}', problem)
        servos = telemetry['servos']
        present = model_angles(self.design, [servos[11 + i]['deg'] for i in range(8)])
        errors = [wrap(t - p) for t, p in zip(self._target, present)]
        self._tries += 1
        if max(abs(e) for e in errors) < HOLD_TOLERANCE or self._tries > HOLD_TRIES:
            return self._end_hold()
        pushing = False
        for i, error in enumerate(errors):
            if abs(error) <= HOLD_DEADBAND:
                continue
            change = max(-HOLD_MAX_CHANGE, min(HOLD_MAX_CHANGE, HOLD_GAIN * error))
            offset = max(-HOLD_MAX_OFFSET, min(HOLD_MAX_OFFSET, self._offsets[i] + change))
            if abs(offset) > abs(self._offsets[i]) and \
                    abs(servos[11 + i].get('current', 0)) >= HOLD_MAX_MA:
                continue                     # wedged: pushing harder only presses the legs together
            self._offsets[i] = offset
            pushing = pushing or abs(error) >= HOLD_TOLERANCE
        if not pushing:
            return self._end_hold()          # every joint still out is wedged
        if not self._send(self._target):
            return self.error
        self._until = self.clock() + HOLD_MS / 1000.0
        return None

    def _end_hold(self):
        self._target = None
        self._until = self.clock()
        return None

    def _send(self, positions):
        goals = [p + o for p, o in zip(positions, self._offsets)]
        if self.robot.move_all(goals, STEP_MS, False):
            return True
        self._fail('could not send a waypoint', Diagnosis(
            'communication', 'the controller did not take a command',
            'Check that the controller dongle is plugged in, then press T.'))
        return False

    def _clear(self):
        self._phases.clear()
        self._steps.clear()
        self._phase = self._fade = self._target = None
        self._waiting = False
        self._offsets = [0.0] * 8

    def _request_cap(self, pwm, then):
        self.robot.set_output_cap(pwm)
        self.stage = 'capping'
        self._after_cap = then
        self._deadline = self.clock() + REPLY_TIMEOUT

    def _fail(self, reason, diagnosis=None):
        """Stop. Without a diagnosis, read the servos back for one."""
        self.stage = 'failed'
        self.error = reason
        self._phases.clear()
        self._steps.clear()
        self._target = None
        self._waiting = False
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
        phase = f' ({self._phase})' if self._phase else ''
        return {
            'released': 'T: Stand up  |  Legs released  |  Esc: Exit',
            'mounted': 'T: Stand up  |  Holding mounting pose  |  Esc: Exit',
            'measuring': 'Reading joint angles...',
            'capping': 'Setting servo output...',
            'rising': f'Standing up{phase}...  |  Esc: Exit and release torque',
            'standing': 'T: Lie down  |  STANDING  |  Esc: Exit and release torque',
            'lowering': f'Lying down{phase}...  |  Esc: Exit and release torque',
            'crouched': 'T: Stand up  |  LYING DOWN - holding  |  Esc: Exit and release torque',
            'checking': 'Checking that every joint got there...',
            'failed': ('Stopped - checking the servos...' if self._diagnosing else
                       f'T: Retry  |  {self.diagnosis.title if self.diagnosis else self.error}'
                       f'  |  Esc: Exit'),
        }[self.stage]
