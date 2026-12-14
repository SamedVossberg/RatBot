"""3D control (I): the robot walks and steers from the Xbox left stick with the IMU walking policy.

The policy runs on the robot (firmware/ratbot_robot, control3d.h): every 20 ms its BNO085's gyro and gravity and the
latest stick go through the actor, and every 5 ms the eight leg goals go out. This side only streams the raw stick at
50 Hz as special command 13, from the frame thread so a slow window redraw cannot hold it up, and follows the robot's
replies (TAG_JOY). The robot applies the deadzone, the curve and the slew limits, eases in from the standing pose,
counts the stick only after it has been centred once, and stops by itself when the stick stops arriving, the IMU goes
quiet or it tips over.

The right stick tilts the body (firmware include/bodyTilt.h): in 3D control while the robot stands still, and from the
standing pose on its own, as a session of its own (start(tilt=True), mode 3) that the robot ends by itself once the body
is level again and the legs are back in the standing pose.

While a session runs the robot, not the GUI, commands the legs, so the GUI's 3D view (robot_view.py) takes them from the
replies, which come every 20 ms: the leg goals the robot last wrote, its lean from the IMU's gravity, and where it has
walked to (Track).

I (RB) switches 3D control on (switch_on) and it stays on until I again, whatever stops the robot: resume() tells the
GUI what to do to walk again. After a restart (a brownout, say) or with torque off it stands the robot up again (T);
after a fall it gets it up (F), AUTO_GET_UPS times in a row and then waits to be set on its feet; anything else (the
IMU silent or not found yet, the stick gone, no answer) it tries again every second while the robot stands.
"""

import math
import time

SEND_S = 0.02           # 50 Hz, the policy's step
ANSWER_S = 1.0          # no reply this long after asking to walk: the robot's firmware predates 3D control
RETRY_S = 1.0           # switched on but stopped: how soon it tries to start again
GET_UP_PAUSE_S = 1.0    # switched on, after a fall: the pause before it gets up
AUTO_GET_UPS = 2        # switched on: falls in a row it gets up from by itself, before it waits to be set upright
STOP_WAIT_S = 3.0       # longest wait for the robot to stop when the GUI quits

STATES = ('off', 'easing', 'walking', 'stopping', 'tilting')
# control3d::Reason
REASONS = {
    0: None,
    1: 'stopped',
    2: 'the stick stopped arriving',
    3: 'the IMU stopped reporting',
    4: 'the robot tipped over',
    5: 'torque went off',
    6: 'no BNO085 IMU answers on the robot',
    7: 'the legs have no commanded pose (stand up with T first)',
    8: 'the robot is not upright',
    9: 'a leg probe is running',
    10: 'torque is off',
    11: 'the legs are not in the standing pose',
}
FELL = 4
IMU_STALE = 3
# Switched on, what the robot needs before it can walk again after stopping, or refusing to start, for these reasons:
# standing up again (torque is off, or the pose lost, as after a restart) or getting up. Any other: trying again.
NEEDS = {4: 'get_up', 8: 'get_up', 5: 'stand', 7: 'stand', 10: 'stand'}
# esp_reset_reason_t (ESP-IDF 4.4): why the robot last started.
RESETS = {0: 'unknown', 1: 'power-on', 2: 'reset pin', 3: 'software restart', 4: 'crash', 5: 'interrupt watchdog',
          6: 'task watchdog', 7: 'watchdog', 8: 'deep sleep', 9: 'brownout', 10: 'SDIO'}
BROWNOUT = 9
# Track: the path shown behind the robot keeps a point every TRAIL_STEP m, the last TRAIL_POINTS of them. A gap between
# replies counts for at most MAX_STEP_S.
TRAIL_STEP = 0.01
TRAIL_POINTS = 1000
MAX_STEP_S = 0.1
WALKING = (2, 3)        # the reported states in which the policy moves the robot: walking, stopping


def restart(reply):
    """Why the robot last started, from a TAG_JOY reply."""
    why = RESETS.get(reply['reset_reason'], f'reset reason {reply["reset_reason"]}')
    return why + (': the supply sagged, charge the battery' if reply['reset_reason'] == BROWNOUT else '')


def wrap(angle):
    """The angle in -pi..pi."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class Track:
    """Where 3D control has walked the robot, for the 3D view: x and y on the floor (m), the heading (rad, left
    positive, 0 with the nose along +x) and the path behind it, from the TAG_JOY replies.

    The heading is the IMU's, carried on from where the last session left it (firmware before the 3D view's fields:
    the turn rate command, integrated). The robot measures no speed, so the distance is its filtered speed command
    integrated along the heading: the path shows where the robot was steered, and drifts from where it went as far as
    it slips or falls short of the command.
    """

    def __init__(self):
        self.reset()

    def reset(self):
        """Back to the middle of the floor, the nose along +x, no path."""
        self.x = self.y = self.heading = 0.0
        self.trail = [(0.0, 0.0)]
        self.version = 0             # counts the changes to trail
        self.begin()

    def begin(self):
        """A new session: its first reply's IMU heading is the one shown now, and no time has passed."""
        self._imu_heading = self._robot_ms = self._clock = None

    def update(self, reply, now):
        """Follow one reply, which arrived at ``now`` (s, the laptop's clock). The time between two replies is the
        robot's own when they carry it."""
        if reply.get('robot_ms') is not None and self._robot_ms is not None:
            dt = ((reply['robot_ms'] - self._robot_ms) % 65536) / 1000.0
        else:
            dt = 0.0 if self._clock is None else now - self._clock
        dt = min(max(dt, 0.0), MAX_STEP_S)
        self._robot_ms, self._clock = reply.get('robot_ms'), now
        speed, turn = reply['command']
        before = self.heading
        if reply.get('heading') is None:
            self.heading += turn * dt
        else:
            if self._imu_heading is not None:
                self.heading += wrap(reply['heading'] - self._imu_heading)
            self._imu_heading = reply['heading']
        if reply['state'] not in WALKING:
            return              # easing, tilting or stopped: the feet stay where they are
        middle = (before + self.heading) / 2.0
        self.x += speed * math.cos(middle) * dt
        self.y += speed * math.sin(middle) * dt
        last = self.trail[-1]
        if math.hypot(self.x - last[0], self.y - last[1]) >= TRAIL_STEP:
            self.trail.append((self.x, self.y))
            del self.trail[:-TRAIL_POINTS]
            self.version += 1


class ImuWalk:
    """One 3D-control session at a time: start() from standing, stop() to slow down and hand back."""

    def __init__(self, robot, clock=time.monotonic):
        self.robot = robot
        self.clock = clock
        self.wanted = False          # the operator wants to walk
        self.state = 'off'           # as the robot last reported it
        self.reason = None
        self.stick = (0.0, 0.0)      # x right, y forward, -1..1; set by the GUI loop
        self.tilt = (0.0, 0.0)       # the right stick, the same way round
        self.tilting = False         # this session tilts the standing robot instead of walking
        self.on = False              # 3D control switched on (I): it stays on until switch_off, whatever stops it
        self.need = None             # switched on and stopped: 'stand' or 'get_up' first, else start once standing
        self.get_ups = 0             # switched on: get-ups since it last walked
        self.status = None           # the last TAG_JOY reply
        self.legs = None             # the leg goals the robot last reported writing, in model terms (3D view)
        self.legs_id = 0             # counts the replies that set legs
        self.track = Track()         # where it has walked to (3D view)
        self.messages = []           # (level, text) for the GUI's log
        self._seq = 0
        self._sent = -math.inf
        self._asked = None           # when walking was asked for, until the robot answers
        self._check = False          # an IMU check is waiting for its reply
        self._uptime = None          # the robot's uptime in its last reply (s), to notice a restart
        self._retry_at = 0.0         # switched on: not before this does resume() act
        self._note = None            # switched on: what the log last said about why it does not walk
        self.legless = False         # a session's replies carry no legs (robot firmware before them): said once

    @property
    def engaged(self):
        """Sending the stick: walking was asked for, or the robot has not stopped yet."""
        return self.wanted or self.state != 'off'

    @property
    def lean(self):
        """Gravity in body axes (x forward, y left, z up) while the robot drives the legs, for the 3D view's lean;
        None otherwise."""
        return self.status['gravity'] if self.state != 'off' and self.status else None

    def switch_on(self):
        """I (RB) while standing: 3D control on, starting now, until switch_off."""
        self.on, self.need, self.get_ups, self._note = True, None, 0, None
        self.start()

    def switch_off(self):
        """I (RB) again: 3D control off, slowing to a stop if it walks."""
        self.on, self.need = False, None
        self.stop()

    def resume(self, standing, busy):
        """Switched on and stopped: what the GUI does now towards walking again. 'stand' (stand the robot up: torque is
        off on it), 'get_up' (it lies after a fall), 'start' (start() has been called) or None (not yet: a motion is
        busy, the robot does not stand, or it is not time to try again)."""
        if not self.on or self.engaged or busy or self.clock() < self._retry_at:
            return None
        need, self.need = self.need, None
        if need == 'stand':
            return 'stand'
        if need == 'get_up':
            self.get_ups += 1
            return 'get_up'
        if standing:
            self.start()
            return 'start'
        return None

    def start(self, tilt=False):
        """Ask to walk, or with tilt to tilt the standing body. A stop packet goes first: the robot starts only after
        one (control3d.cpp, armed)."""
        self.wanted, self.tilting, self.stick, self._asked = True, tilt, (0.0, 0.0), self.clock()
        self._send(0)

    def stop(self):
        """Slow to a stop (or level the body); the robot reports 'off' once it treads in place (or stands)."""
        self.wanted = False

    def check_imu(self):
        """Ask the robot for one status reply with its IMU readings, without moving."""
        self._check = True
        self._send(2)

    def tick(self):
        """Send the stick when it is due. Call often (the GUI's frame thread)."""
        now = self.clock()
        if not self.engaged or now - self._sent < SEND_S:
            return
        if self.wanted and self._asked is not None and now - self._asked > ANSWER_S:
            self.wanted, self._asked = False, None
            if self.on and not self.tilting:
                self._carry_on(None, 'the robot does not answer (restarting, or out of power?)')
            else:
                self.messages.append(('error', f'{self._title}: the robot did not answer. It may have restarted or '
                                               'lost power (check the battery); a robot without the 3D control '
                                               'firmware, with body tilt for the right stick, needs '
                                               'firmware/ratbot_robot flashed.'))
            self._send(0)
            return
        self._send((3 if self.tilting else 1) if self.wanted else 0)

    def feed(self, reply):
        """A TAG_JOY reply. Returns 'stopped' when the robot has just handed the legs back after walking (the GUI
        then eases them to its standing pose), 'fell' when it stopped because it tipped over, else None (also when
        it stopped with torque off, or restarted: switched on, resume() then stands it up again)."""
        if reply.get('kind') != 'imu_walk':
            return None
        before = self.state
        self.status = reply
        self.state = STATES[reply['state']] if reply['state'] < len(STATES) else 'off'
        self.reason = REASONS.get(reply['reason'], f'reason {reply["reason"]}')
        if self.state != 'off' or before != 'off':
            self._follow(reply, starting=before == 'off')
        uptime, restarted = reply.get('uptime_s', 0), False
        if uptime:   # firmware before the robot's diagnostics sends 0
            if self._uptime is not None and uptime < self._uptime:
                self.messages.append(('warning', f'The robot restarted {uptime} s ago ({restart(reply)}).'))
                restarted = True
            self._uptime = uptime
        if self._check and not self.engaged:
            self._check = False
            g, w = reply['gravity'], reply['gyro']
            where = f'BNO085 at 0x{reply["imu_address"]:02X}' if reply['imu_found'] else 'no BNO085 found'
            self.messages.append(('info', f'IMU ({where}): gravity {g[0]:+.2f} {g[1]:+.2f} {g[2]:+.2f}, '
                                          f'gyro {w[0]:+.2f} {w[1]:+.2f} {w[2]:+.2f} rad/s'
                                          + ('' if reply['imu_fresh'] else ', not reporting')))
            if uptime:
                self.messages.append(('info', f'Robot up {uptime} s, last start: {restart(reply)}. IMU since then: '
                                              f'{reply["imu_dropouts"]} dropouts (longest '
                                              f'{reply["imu_longest_gap_ms"]} ms), reports enabled again '
                                              f'{reply["imu_reenables"]}x, BNO085 reset {reply["imu_resets_asked"]}x '
                                              f'by the robot, {reply["imu_resets"]} BNO085 resets in all'
                                              + (f'; searched {reply["imu_searches"]}x without finding it, closed '
                                                 f'and looked for again {reply["imu_reopens"]}x'
                                                 if reply.get('imu_searches') is not None else '') + '.'))
        if self.state != 'off':
            self._asked = None
            if before == 'off' and not self.tilting:
                self._note = None
                self.messages.append(('info', '3D control: easing into the gait. Centre the stick once, then '
                                              'walk and steer with it; I switches it off.'))
                if reply.get('legs') is None and not self.legless:
                    self.legless = True
                    self.messages.append(('warning', 'The robot does not report its legs, so the 3D view cannot '
                                                     'show them walking: flash firmware/ratbot_robot.'))
            if self.state == 'walking':
                self.get_ups = 0
            return None
        if before == 'off':
            if self.wanted and (reply['reason'] or restarted):
                # Refused to start.
                self.wanted, self._asked = False, None
                if self.on and not self.tilting:
                    self._carry_on(reply['reason'], self.reason, restarted)
                else:
                    self.messages.append(('error', f'{self._title} did not start: {self.reason}.'))
            return None
        self.wanted = False
        if self.on and not self.tilting:
            need = self._carry_on(reply['reason'], self.reason, restarted)
            return 'fell' if reply['reason'] == FELL else ('stopped' if need is None else None)
        if reply['reason'] == FELL:
            self.messages.append(('error', f'{self._title} stopped: the robot tipped over. F gets it up.'))
            return 'fell'
        if reply['reason'] == IMU_STALE:
            self.messages.append(('warning', f'{self._title} stopped: {self.reason} (none for '
                                             f'{reply["imu_age_ms"]} ms). I while lying down checks the IMU.'))
        elif reply['reason'] not in (0, 1):
            self.messages.append(('warning', f'{self._title} stopped: {self.reason}.'))
        elif not self.tilting:
            self.messages.append(('info', '3D control stopped.'))
        return 'stopped'

    def _carry_on(self, reason, why, restarted=False):
        """Switched on, and the robot stopped or would not start (control3d::Reason ``reason``, None: no answer):
        what it needs before walking again, for resume(), and a line in the log once per cause (it may try every
        second). Returns the need."""
        need = 'stand' if restarted else NEEDS.get(reason)
        if need == 'stand':
            note = 'standing the robot up again' + (', it restarted' if restarted else f' ({why})')
        elif need == 'get_up' and self.get_ups < AUTO_GET_UPS:
            note = f'{why}: it gets up in {GET_UP_PAUSE_S:g} s (I switches 3D control off)'
        elif need == 'get_up':
            need, note = None, f'{why} again: set it on its feet (by hand, or F) and it walks on'
        else:
            note = f'{why}, trying again every {RETRY_S:g} s while it stands'
        self.need = need
        self._retry_at = self.clock() + (GET_UP_PAUSE_S if need == 'get_up' else 0.0 if need else RETRY_S)
        if note != self._note:
            self._note = note
            self.messages.append(('warning', f'3D control stays on: {note}.'))
        return need

    def _follow(self, reply, starting):
        """A reply from a running session (or the one that ends it): the legs and the track for the 3D view."""
        if starting:
            self.track.begin()
        self.track.update(reply, self.clock())
        if reply.get('legs') is not None:
            # The robot's goals carry the whole turns the GUI added (espnow.set_turn_offsets); the model has none.
            offsets = getattr(self.robot, 'turn_offsets', None) or [0] * 8
            self.legs = [deg - 360 * turns for deg, turns in zip(reply['legs'], offsets)]
            self.legs_id += 1

    @property
    def _title(self):
        return 'Tilting' if self.tilting else '3D control'

    def _send(self, mode):
        x, y = self.stick if mode == 1 else (0.0, 0.0)
        rx, ry = self.tilt if mode in (1, 3) else (0.0, 0.0)
        self._seq = (self._seq + 1) % 65536
        self.robot.send_stick(x, y, self._seq, mode, rx, ry)
        if mode != 2:
            self._sent = self.clock()
