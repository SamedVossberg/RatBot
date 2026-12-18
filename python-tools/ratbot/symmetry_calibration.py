"""Symmetry calibration (O): line the left and right legs up on their stops, so the robot stands and walks straight.

The mounting-pose calibration keys every crank to its servo, but legs bent a little still put a left and a right leg
in different places for the same command. This measures where each leg actually stops instead:

1. With the robot lifted so the legs hang free, the legs are released (if they were not), read, and driven to the
   standing pose at low output along a checked path (stand_up.plan_ease).
2. From there every joint is swept to its stops, one joint and direction of all four legs at a time, its partner
   held at the standing angle on both sides (the firmware's hold start, legProbe.h). The sweeps are bounded as at
   start-up (leg_detection.plan_round), for the fitted design only.
3. The legs are released and joint_trim.solve lines each front and hind pair up on its more restrictive stop and
   gives both sides one gait range. The result is shown in the log; Enter stores it on the robot, which applies it to
   every leg command from then on (firmware include/jointTrim.h), Esc throws it away.

Backspace before starting clears the calibration stored on the robot. Nothing here blocks: update() advances the
sequence, feed() takes the robot's replies, messages collects lines for the log.
"""

import time
from collections import deque

import joint_trim
from espnow import PROBE_STATUS_OK
from leg_detection import PROBE_PWM, ROUNDS, measurements_from, plan_round
from servo_health import Diagnosis, after_probe, check, no_answer
from squro_gait import standing_positions
from stand_up import STEP_MS, model_angles, plan_ease, plan_unfold

HOLD_PWM = 300             # Goal PWM while the lifted legs hold the standing pose, ~34 %
STANCE_TOLERANCE = 6.0     # deg a lifted joint may sit off the standing pose before the sweeps
SETTLE_S = 0.5             # after the last waypoint, before the read-back
REPLY_TIMEOUT = 1.5
PROBE_TIMEOUT = 20.0
# Stages in which the legs may hold torque: cancelling or failing releases them.
HOLDING = ('capping', 'moving', 'checking', 'probing', 'diagnosing')


def _calibration(reply):
    return {key: list(reply[key]) for key in ('offsets', 'low', 'high')}


class SymmetryCalibration:
    def __init__(self, robot, clock=time.monotonic):
        self.robot = robot
        self.clock = clock
        self.design = None
        self.stage = None
        self.messages = []           # (level, text) for the log
        self.result = None           # joint_trim.solve's output once measured
        self.current = None          # the calibration the robot used when this run started
        self.diagnosis = None
        self.error = None
        self.measurement = {}
        self._stance = None
        self._start_pose = None
        self._angles = None
        self._steps = deque()
        self._until = 0.0
        self._deadline = 0.0
        self._round = 0
        self._bounds = None
        self._failure = None
        self._clearing = False

    @property
    def active(self):
        return self.stage is not None

    def blocks_movement(self):
        return self.active

    # --- control -----------------------------------------------------------
    def open(self, design):
        """Show the instructions; nothing moves until Enter."""
        self.design = design
        self._stance = standing_positions(design)
        self.stage = 'confirm'
        self.result = self.diagnosis = self.error = None

    def enter(self):
        """Enter: start (or retry), or store the measured result."""
        if self.stage in ('confirm', 'failed'):
            self._start()
        elif self.stage == 'result':
            self.robot.send_trim(*joint_trim.wire_values(self.result))
            self._clearing = False
            self._wait('saving')

    def clear(self):
        """Backspace before starting: the robot forgets its stored calibration."""
        if self.stage not in ('confirm', 'failed'):
            return
        if self.robot.torque_on:
            self.robot.disable_torque()
        self.robot.clear_trim()
        self._clearing = True
        self._wait('saving')

    def cancel(self):
        """Esc: stop wherever it is; legs that hold torque are released."""
        if not self.active:
            return
        if self.stage == 'probing':
            self.robot.abort_probe()
        if self.stage in HOLDING:
            self.robot.disable_torque()
            self.messages.append(('info', 'Symmetry calibration cancelled; the legs are released.'))
        elif self.stage == 'result':
            self.messages.append(('info', 'Symmetry calibration discarded; the robot keeps the one it had.'))
        self.stage = None

    # --- replies -----------------------------------------------------------
    def feed(self, reply):
        kind = reply['kind']
        if kind == 'trim' and self.stage == 'querying':
            self.current = _calibration(reply)
            self.robot.request_telemetry()
            self._wait('reading')
        elif kind == 'trim' and self.stage == 'saving':
            self._saved(reply)
        elif kind == 'telemetry' and self.stage == 'reading':
            self._begin(reply)
        elif kind == 'cap' and self.stage == 'capping':
            if reply['confirmed'] != 0xFF:
                missing = [11 + i for i in range(8) if not reply['confirmed'] & (1 << i)]
                return self._fail('not every leg servo confirmed the output cap', Diagnosis(
                    'communication', f'servo ID {", ".join(map(str, missing))} did not confirm the output cap',
                    'Check the cables, then press Enter to try again.', missing))
            self.robot.arm(self._start_pose)
            self.stage, self._until = 'moving', self.clock()
        elif kind == 'telemetry' and self.stage == 'checking':
            problem = check(reply, self._stance, tolerance=STANCE_TOLERANCE)
            if problem:
                return self._fail('the legs did not reach the standing pose', problem)
            self._angles = model_angles(self.design, [reply['servos'][11 + i]['deg'] for i in range(8)])
            self.measurement, self._round = {}, 0
            self._send_round()
        elif kind == 'probe' and self.stage == 'probing':
            if reply['status'] != PROBE_STATUS_OK:
                self.robot.disable_torque()
                self._failure = (reply['status'], reply['status_text'])
                self.robot.request_telemetry()
                return self._wait('diagnosing')
            part, direction = ROUNDS[self._round]
            self.measurement.update(measurements_from(reply, part, direction, self._bounds))
            self._round += 1
            self._send_round()
        elif kind == 'telemetry' and self.stage == 'diagnosing':
            status, text = self._failure
            self._fail(f'sweep {self._round + 1} stopped: {text}', after_probe(status, text, reply))

    def update(self):
        now = self.clock()
        if self.stage in ('querying', 'reading', 'capping', 'checking', 'saving', 'diagnosing', 'probing'):
            if now > self._deadline:
                if self.stage == 'querying':
                    return self._fail('the robot does not answer the calibration query', Diagnosis(
                        'communication', 'no reply to special command 15',
                        'The symmetry calibration needs the robot firmware from this branch: flash it, then '
                        'press Enter.'))
                if self.stage == 'probing':
                    self.robot.abort_probe()
                return self._fail(f'no reply from the robot while {self.stage}', no_answer())
        if self.stage != 'moving' or now < self._until:
            return
        if self._steps:
            self.robot.move_all(self._steps.popleft(), STEP_MS, False)
            self._until = now + STEP_MS / 1000.0 + (0.0 if self._steps else SETTLE_S)
            return
        self.robot.request_telemetry()
        self._wait('checking')

    # --- steps -------------------------------------------------------------
    def _start(self):
        self.diagnosis = self.error = self.result = None
        if self.robot.torque_on:
            self.robot.disable_torque()    # the robot is lifted: the legs drop to hanging
        self.robot.query_trim()
        self._wait('querying')

    def _begin(self, telemetry):
        problem = check(telemetry)
        if problem:
            return self._fail(problem.detail, problem)
        present = [telemetry['servos'][11 + i]['deg'] for i in range(8)]
        start = model_angles(self.design, present)
        unfold, unfolded, error = plan_unfold(self.design, start)
        waypoints, error = (None, error) if error else plan_ease(self.design, unfolded, self._stance)
        if error:
            return self._fail(error, Diagnosis('pose', error, 'Turn that leg by hand back to its usual pose, then '
                                               'press Enter.'))
        # Commands follow each servo's own turn, so nothing spins a revolution.
        self.robot.set_turn_offsets(present, start)
        self._start_pose, self._steps = start, deque(unfold + waypoints)
        self.robot.set_output_cap(HOLD_PWM)
        self._wait('capping')

    def _send_round(self):
        while self._round < len(ROUNDS):
            part, direction = ROUNDS[self._round]
            excursions, self._bounds = plan_round(self._angles, [self.design], part, direction)
            if any(excursions):
                self.robot.start_probe(excursions, PROBE_PWM, from_hold=True)
                self._deadline = self.clock() + PROBE_TIMEOUT
                self.stage = 'probing'
                return
            self._round += 1
        self.robot.disable_torque()
        self.result = joint_trim.solve(self.measurement, self._stance, self.current)
        self.stage = 'result'
        self.messages.append(('info', 'Symmetry calibration measured; the legs are released:'))
        self.messages += [('info', line) for line in self.result['lines']]
        self.messages += [('warning', line) for line in self.result['problems']]
        self.messages.append(('info', 'Enter stores it on the robot, Esc discards it.'))

    def _saved(self, reply):
        if reply['status'] != 0:
            return self._fail(f'the robot did not store it: {reply["status_text"]}', Diagnosis(
                'state', reply['status_text'], 'Release the legs, then press Enter to try again.'))
        stored = _calibration(reply)
        wanted = joint_trim.empty() if self._clearing else self.result
        if not joint_trim.same(stored, wanted):
            return self._fail('the robot reports a different calibration than was sent', Diagnosis(
                'communication', 'the stored calibration does not match', 'Press Enter to measure again.'))
        self.robot.gait_limits = list(zip(stored['low'], stored['high'])) if reply['calibrated'] else None
        if self._clearing:
            self.messages.append(('info', 'Symmetry calibration cleared on the robot.'))
        else:
            self.messages.append(('info', f'Symmetry calibration stored: {joint_trim.describe(stored)}. '
                                          f'Stand up (T) to use it.'))
        self.stage = None

    def _wait(self, stage):
        self.stage = stage
        self._deadline = self.clock() + REPLY_TIMEOUT

    def _fail(self, error, diagnosis):
        if self.stage in HOLDING:
            self.robot.disable_torque()
        self.stage, self.error, self.diagnosis = 'failed', error, diagnosis
        self.messages.append(('error', f'Symmetry calibration stopped: {error}.'))
        self.messages.append(('error', diagnosis.text()))
        return error

    # --- presentation ------------------------------------------------------
    def label(self):
        if self.stage == 'confirm':
            return ('SYMMETRY CALIBRATION  |  Lift the robot so all four legs hang free  |  Enter: start   '
                    'Backspace: clear stored   Esc: cancel')
        if self.stage in ('querying', 'reading', 'capping'):
            return 'Symmetry calibration: reading the robot...  |  Esc: cancel'
        if self.stage in ('moving', 'checking'):
            return 'Symmetry calibration: legs to the standing pose...  |  Keep hands clear   Esc: cancel'
        if self.stage == 'probing':
            part, direction = ROUNDS[self._round]
            joint = 'elbows (q1)' if part == 'q1' else 'shoulders (q2)'
            return (f'Symmetry calibration: sweep {self._round + 1} of {len(ROUNDS)}, {joint} '
                    f'{"+" if direction > 0 else "-"}  |  Keep hands clear   Esc: cancel')
        if self.stage == 'diagnosing':
            return 'Symmetry calibration: a sweep stopped, checking the servos...'
        if self.stage == 'result':
            return 'Symmetry calibration measured (see the log)  |  Enter: store on the robot   Esc: discard'
        if self.stage == 'saving':
            return 'Symmetry calibration: storing on the robot...'
        if self.stage == 'failed':
            return 'Symmetry calibration stopped (see the log)  |  Enter: retry   Esc: close'
        return ''

    def over(self, pose):
        """``pose`` (the stand-up) as the control panel should show it while this runs."""
        return _Showing(pose, self)


class _Showing:
    """The stand-up's picture with this calibration's status line, and its failure card when it failed."""

    def __init__(self, pose, calibration):
        self._pose, self._calibration = pose, calibration

    def __getattr__(self, name):
        if name in ('stage', 'diagnosis', 'error') and self._calibration.stage == 'failed':
            return getattr(self._calibration, name)
        return getattr(self._pose, name)

    def label(self):
        return self._calibration.label()
