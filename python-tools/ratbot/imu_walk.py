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
"""

import math
import time

SEND_S = 0.02           # 50 Hz, the policy's step
ANSWER_S = 1.0          # no reply this long after asking to walk: the robot's firmware predates 3D control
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
# esp_reset_reason_t (ESP-IDF 4.4): why the robot last started.
RESETS = {0: 'unknown', 1: 'power-on', 2: 'reset pin', 3: 'software restart', 4: 'crash', 5: 'interrupt watchdog',
          6: 'task watchdog', 7: 'watchdog', 8: 'deep sleep', 9: 'brownout', 10: 'SDIO'}
BROWNOUT = 9


def restart(reply):
    """Why the robot last started, from a TAG_JOY reply."""
    why = RESETS.get(reply['reset_reason'], f'reset reason {reply["reset_reason"]}')
    return why + (': the supply sagged, charge the battery' if reply['reset_reason'] == BROWNOUT else '')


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
        self.status = None           # the last TAG_JOY reply
        self.messages = []           # (level, text) for the GUI's log
        self._seq = 0
        self._sent = -math.inf
        self._asked = None           # when walking was asked for, until the robot answers
        self._check = False          # an IMU check is waiting for its reply
        self._uptime = None          # the robot's uptime in its last reply (s), to notice a restart

    @property
    def engaged(self):
        """Sending the stick: walking was asked for, or the robot has not stopped yet."""
        return self.wanted or self.state != 'off'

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
            self.messages.append(('error', f'{self._title}: the robot did not answer. It may have restarted or '
                                           'lost power (check the battery); a robot without the 3D control firmware, '
                                           'with body tilt for the right stick, needs firmware/ratbot_robot flashed.'))
            self._send(0)
            return
        self._send((3 if self.tilting else 1) if self.wanted else 0)

    def feed(self, reply):
        """A TAG_JOY reply. Returns 'stopped' when the robot has just handed the legs back after walking (the GUI
        then eases them to its standing pose), 'fell' when it stopped because it tipped over, else None."""
        if reply.get('kind') != 'imu_walk':
            return None
        before = self.state
        self.status = reply
        self.state = STATES[reply['state']] if reply['state'] < len(STATES) else 'off'
        self.reason = REASONS.get(reply['reason'], f'reason {reply["reason"]}')
        uptime = reply.get('uptime_s', 0)
        if uptime:   # firmware before the robot's diagnostics sends 0
            if self._uptime is not None and uptime < self._uptime:
                self.messages.append(('warning', f'The robot restarted {uptime} s ago ({restart(reply)}).'))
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
                                              f'by the robot, {reply["imu_resets"]} BNO085 resets in all.'))
        if self.state != 'off':
            self._asked = None
            if before == 'off' and not self.tilting:
                self.messages.append(('info', '3D control: easing into the gait. Centre the stick once, then '
                                              'walk and steer with it; I stops.'))
            return None
        if before == 'off':
            if self.wanted and reply['reason']:
                # Refused to start.
                self.wanted, self._asked = False, None
                self.messages.append(('error', f'{self._title} did not start: {self.reason}.'))
            return None
        self.wanted = False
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
