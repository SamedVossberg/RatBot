
'''
Written by yufeng.wu0902@gmail.com

Python class that passes arguments to connected ESP32C3 controller, which
then sends commands wirelessly to the robot via ESPNow.
'''

import serial

import joint_trim

DEFAULT_JOINTLIST = [i + 11 for i in range(8)]

# Robot replies arrive from the controller as one line of 100 numbers. These
# tags in the first number mark the replies used for leg detection; they sit
# above anything a battery reading or a recorded sample can produce.
TAG_TELEMETRY = 61001
TAG_PROBE = 61002
TAG_CAP = 61003
TAG_GAIN = 61004
TAG_JOY = 61005          # 3D control's status (firmware/ratbot_robot/include/control3d.h)
TAG_TRIM = 61006         # the symmetry calibration in use (firmware/ratbot_robot/include/jointTrim.h)
TAGS = (TAG_TELEMETRY, TAG_PROBE, TAG_CAP, TAG_GAIN, TAG_JOY, TAG_TRIM)

# Probe outcomes, matching firmware/ratbot_robot/include/legProbe.h.
REASONS = {0: 'none', 1: 'contact', 2: 'overcurrent', 3: 'bound', 4: 'held'}
STATUSES = {
    0: 'ok', 1: 'robot busy with another probe', 2: 'request refused',
    3: 'a servo still has torque on', 4: 'a servo reports a fault or does not answer',
    5: 'servo setup failed', 6: 'a servo raised a hardware fault',
    7: 'a servo stopped answering', 8: 'a held joint was pushed out of place',
    9: 'aborted', 10: 'sweep timed out',
    11: 'torque-off could not be confirmed on every servo',
    12: 'a leg is released; a sweep from the held pose needs every leg holding',
}
# Symmetry calibration replies (jointTrim.h JointTrim::Status).
TRIM_STATUSES = {
    0: 'ok', 1: 'refused: a leg holds torque', 2: 'refused: values out of range',
    3: 'the robot could not store it', 4: 'refused: a part of it did not arrive',
}
TRIM_KINDS = {'offsets': 0, 'low': 1, 'high': 2, 'commit': 3, 'query': 4, 'clear': 5}
TRIM_NO_LIMIT = 1000.0

# The controller forwards a command as one ESP-NOW packet of at most 99
# characters (ratbot_controller CharMessage.data). A longer command is split in
# two, and the robot reads the second piece as goals for the first joints.
MAX_COMMAND_CHARS = 99
PROBE_STATUS_OK = 0
PROBE_RESTORE_FAILED = 11


def ticks_to_deg(ticks):
    # Firmware convention: 0 deg = 4096 ticks, 4096 ticks per turn.
    return (ticks - 4096) * 360.0 / 4096.0


def parse_values(line):
    """A reply line as a list of ints, or None if it is not one."""
    if isinstance(line, bytes):
        line = line.decode('utf-8', errors='replace')
    parts = line.strip().split()
    if not parts or not all(p.isdigit() for p in parts):
        return None
    return [int(p) for p in parts]


def decode_reply(values):
    """Decode a tagged reply, or return None for anything else."""
    if not values or values[0] not in TAGS:
        return None
    if values[0] == TAG_TELEMETRY:
        servos = {}
        for i in range(min(values[1], 9)):
            flags, position, current, error = values[2 + i * 4: 6 + i * 4]
            servos[11 + i] = {
                'responding': bool(flags & 1), 'torque': bool(flags & 2),
                'fault': bool(flags & 4), 'ticks': position - 32768,
                'deg': ticks_to_deg(position - 32768), 'current': current - 32768,
                'error': error,
                # Input voltage (V); None from firmware before it, or when unread.
                'volts': values[38 + i] / 10.0 if len(values) > 38 + i and values[38 + i] else None,
            }
        return {'kind': 'telemetry', 'servos': servos}
    if values[0] == TAG_PROBE:
        joints = []
        # Slots 0-7 are the leg joints (IDs 11-18); slot 8 is the head (ID 19).
        for i in range(9):
            flags, reason, start, stop, peak, deflection = values[2 + i * 6: 8 + i * 6]
            joints.append({
                'involved': bool(flags & 1), 'swept': bool(flags & 2),
                'reason': REASONS.get(reason, 'unknown'),
                'start': ticks_to_deg(start - 32768) if flags & 1 else None,
                'stop': ticks_to_deg(stop - 32768) if flags & 1 else None,
                'peak_current': peak, 'deflection': deflection * 360.0 / 4096.0,
            })
        return {'kind': 'probe', 'status': values[1],
                'status_text': STATUSES.get(values[1], 'unknown status'), 'joints': joints}
    if values[0] == TAG_GAIN:
        return {'kind': 'gain', 'gain': values[1], 'confirmed': values[2]}
    if values[0] == TAG_TRIM:
        def deg(v):
            return (v - 32768) / 10.0

        def end(v):
            return None if abs(deg(v)) >= TRIM_NO_LIMIT - 0.5 else deg(v)
        return {'kind': 'trim', 'status': values[1], 'status_text': TRIM_STATUSES.get(values[1], 'unknown status'),
                'calibrated': bool(values[2]), 'offsets': [deg(v) for v in values[3:11]],
                'low': [end(v) for v in values[11:19]], 'high': [end(v) for v in values[19:27]]}
    if values[0] == TAG_JOY:
        signed = [v - 32768 for v in values[4:12]]
        return {'kind': 'imu_walk', 'state': values[1], 'reason': values[2],
                'imu_found': bool(values[3] & 1), 'imu_fresh': bool(values[3] & 2),
                'gyro': tuple(v / 1000.0 for v in signed[0:3]),        # rad/s, body axes
                'gravity': tuple(v / 10000.0 for v in signed[3:6]),    # unit, body axes
                'command': (signed[6] / 1000.0, signed[7] / 1000.0),   # filtered vx m/s, wz rad/s
                'infer_us': values[12], 'worst_us': values[13], 'late': values[14],
                'seq': values[15], 'imu_age_ms': values[16], 'needs_neutral': bool(values[17]),
                'imu_address': values[18], 'stand_level': values[19],   # stand mode: 0 parked
                # Body tilt, deg (roll: right side down, pitch: nose down): what the legs make, trim included; what
                # the IMU measures since the tilt stance; the IMU trim.
                'tilt': tuple((v - 32768) / 100.0 for v in values[20:22]),
                'tilt_measured': tuple((v - 32768) / 100.0 for v in values[22:24]),
                'tilt_trim': tuple((v - 32768) / 100.0 for v in values[24:26]),
                # Why the robot last started (esp_reset_reason_t) and how long ago (s; 0 from firmware before it), and
                # the IMU since: report gaps past 50 ms and the longest (ms), the watchdog's kicks (reports enabled
                # again, BNO085 resets asked), the resets the BNO085 reported.
                'reset_reason': values[26], 'uptime_s': values[27], 'imu_dropouts': values[28],
                'imu_longest_gap_ms': values[29], 'imu_reenables': values[30], 'imu_resets_asked': values[31],
                'imu_resets': values[32],
                # For the 3D view (None from firmware before them): the leg goals the robot last wrote (wire degrees,
                # turn offsets included), its heading (rad about the vertical, left positive, from where the BNO085
                # started) and when it sent this reply (ms, wrapping at 65536).
                'legs': tuple((v - 32768) / 20.0 for v in values[34:42]) if values[33] else None,
                'heading': (values[42] - 32768) / 10000.0 if values[33] else None,
                'robot_ms': values[43] if values[33] else None,
                # The IMU task's searches that found no BNO085, and the times it closed a silent one and looked for
                # it again (0 from firmware before them, which only looked once, at boot).
                'imu_searches': values[44] if values[33] else None,
                'imu_reopens': values[45] if values[33] else None,
                # Heading hold (walking with the turn axis centred): holding, and its heading error (deg, + left).
                'heading_hold': bool(values[46]), 'heading_error': (values[47] - 32768) / 100.0}
    return {'kind': 'cap', 'pwm': values[1], 'confirmed': values[2]}

class q8_espnow:
    def __init__(self, port, joint_list = DEFAULT_JOINTLIST, baud = 115200):
        self.DEVICENAME = port
        self.BAUDRATE = baud
        self.JOINTS = joint_list
        self.prev_pos = [90 for i in range(8)]
        self.prev_profile = 0
        self.torque_on = False
        # Whole turns added to each joint's command, so commands land on the
        # turn the servo's reading is on (see set_turn_offsets).
        self.turn_offsets = [0] * 8
        # The symmetry calibration's gait range per joint, (low, high) model angles with None for an open end, once
        # the robot has said it keeps one (query_trim); limit() clamps gait frames to it.
        self.gait_limits = None
        # Called with (model angles, move ms) for every leg command sent.
        self.listeners = []

        # Initialize serial communication with ESP32-C3
        self.serialHandler = serial.Serial(self.DEVICENAME, self.BAUDRATE)

    def enable_torque(self):
        self.serialHandler.write("0,0,0,0,0,0,0,0,0,0,1;".encode())
        self.torque_on = True
        return True
    
    def disable_torque(self):
        self.serialHandler.write("0,0,0,0,0,0,0,0,0,0,0;".encode())
        self.torque_on = False
        return True
    
    def check_battery(self):
        self.serialHandler.write("0,0,0,0,0,0,0,0,1,0,0;".encode())
        return True
    
    def record_data(self):
        self.serialHandler.write("0,0,0,0,0,0,0,0,2,0,0;".encode())
        return True
    
    def finish_recording(self):
        self.serialHandler.write("0,0,0,0,0,0,0,0,3,0,1;".encode())
        return True
    
    def send_jump(self):
        self.serialHandler.write("0,0,0,0,0,0,0,0,4,0,0;".encode())
        return True

    def send_recover(self):
        # Clears latched servo faults and re-enables torque on the robot. The
        # local flag must follow, or the next move_all would carry torque=0 and
        # the firmware would read that as a request to switch torque back off.
        self.serialHandler.write("0,0,0,0,0,0,0,0,5,0,1;".encode())
        self.torque_on = True
        return True

    def request_telemetry(self):
        """Ask for a read-only snapshot of all nine servos (reply TAG_TELEMETRY)."""
        self.serialHandler.write(f"0,0,0,0,0,0,0,0,6,0,{int(self.torque_on)};".encode())
        return True

    def start_probe(self, excursions, pwm, from_hold=False):
        """Sweep joints by signed bounds in degrees, 0 = not swept (reply TAG_PROBE).

        Torque must be off. The robot holds each swept joint's partner, stops
        at contact or at the bound, returns the joints and releases them.
        from_hold: every leg holds torque instead, at the pose to sweep from;
        after a clean sweep and return the legs keep holding it (firmware from
        the symmetry calibration on).
        """
        fields = ",".join(f"{float(e):.1f}" for e in excursions)
        self.serialHandler.write(f"{fields},7,{int(pwm)},{int(bool(from_hold))};".encode())
        return True

    def _trim_packet(self, values, kind):
        fields = ",".join(f"{float(v):.2f}" for v in values)
        return f"{fields},15,{TRIM_KINDS[kind]},{int(self.torque_on)};"

    def send_trim(self, offsets, lows, highs):
        """Store a symmetry calibration on the robot (reply TAG_TRIM, the calibration now in use).

        Offsets, lows and highs in degrees, eight each, open range ends as +-TRIM_NO_LIMIT. The robot takes it only
        with the legs released and only when all three parts arrived; it keeps it across restarts.
        """
        for values, kind in ((offsets, 'offsets'), (lows, 'low'), (highs, 'high')):
            self.serialHandler.write(self._trim_packet(values, kind).encode())
        self.serialHandler.write(self._trim_packet([0] * 8, 'commit').encode())
        return True

    def query_trim(self):
        """Ask for the symmetry calibration in use (reply TAG_TRIM; none from firmware before it)."""
        self.serialHandler.write(self._trim_packet([0] * 8, 'query').encode())
        return True

    def clear_trim(self):
        """Forget the symmetry calibration (reply TAG_TRIM). Legs released only."""
        self.serialHandler.write(self._trim_packet([0] * 8, 'clear').encode())
        return True

    def limit(self, positions):
        """Gait frame positions (model angles, FL FR BL BR) clamped to the symmetry calibration's gait range."""
        if not self.gait_limits:
            return list(positions)
        return [joint_trim.clamp(p, low, high) for p, (low, high) in zip(positions, self.gait_limits)]

    def start_head_probe(self, bound, pwm):
        """Sweep the head (ID 19) by a signed bound in degrees (reply TAG_PROBE, slot 8)."""
        self.serialHandler.write(f"{float(bound):.1f},0,0,0,0,0,0,0,11,{int(pwm)},0;".encode())
        return True

    def move_head(self, deg, ms):
        """Head yaw in degrees from its centre, reached over ``ms``; no reply.

        The robot clamps to +-90 deg and caps the head's output at ~40 %; the
        caller keeps the angle inside the measured collision limits.
        """
        self.serialHandler.write(f"{float(deg):.1f},0,0,0,0,0,0,0,10,{int(ms)},{int(self.torque_on)};".encode())
        return True

    def send_stick(self, x, y, seq, mode, rx=0.0, ry=0.0):
        """3D control (special command 13): the raw left stick, x right and y forward (-1..1), a sequence number,
        the mode (1 walk, 0 stop, 2 report the IMU only, 3 tilt the standing body) and the raw right stick, which
        tilts the body, the same way round. The robot applies the deadzones, the curve and the slew limits itself and
        replies with TAG_JOY."""
        x, y, rx, ry = (max(-1.0, min(1.0, float(v))) for v in (x, y, rx, ry))
        self.serialHandler.write(f"{x:.3f},{y:.3f},{int(seq) % 65536},{int(mode)},{rx:.3f},{ry:.3f},0,0,13,0,"
                                 f"{int(self.torque_on)};".encode())
        return True

    def abort_probe(self):
        self.serialHandler.write("0,0,0,0,0,0,0,0,8,0,0;".encode())
        return True

    def set_output_cap(self, pwm):
        """Goal PWM cap for normal motion on IDs 11-18, 885 = full (reply TAG_CAP)."""
        self.serialHandler.write(f"{int(pwm)},0,0,0,0,0,0,0,9,0,{int(self.torque_on)};".encode())
        return True

    def set_p_gain(self, gain):
        """Position P gain on IDs 11-18, 400 to 800 (reply TAG_GAIN). Kept until
        set again; torque off and X (recover) go back to 400."""
        self.serialHandler.write(f"{int(gain)},0,0,0,0,0,0,0,12,0,{int(self.torque_on)};".encode())
        return True

    def set_turn_offsets(self, present_deg, model_deg):
        """Pick, per joint, the whole turn that puts model angles on the servo's turn.

        An extended-position servo starts each power-up with its reading in one
        fixed turn. A leg that sat past that turn's edge at switch-on reads 360
        degrees away from the angle the kinematic model uses for the same pose;
        commanding the model angle would turn it a full revolution. present_deg
        is the reading, model_deg the same pose as the model expresses it.
        """
        self.turn_offsets = [round((p - m) / 360.0) for p, m in zip(present_deg, model_deg)]
        return list(self.turn_offsets)

    def arm(self, model_positions):
        """Torque on, holding the given pose, with nothing moving.

        With torque off, goals are written first (the firmware writes goals on
        a packet that leaves torque unchanged), then torque comes on. With
        torque already on, the goals are simply updated: dropping torque to
        re-arm would let a standing robot fall.
        """
        if self.torque_on:
            return self.move_all(model_positions, 0, False)
        self.move_all(model_positions, 0, False)
        return self.enable_torque()

    def add_listener(self, listener):
        """listener(model angles, move ms) hears every leg command that goes out."""
        self.listeners.append(listener)

    def move_all(self, joints_pos, dur = 0, record = True):
        # Expects 8 positions in deg. For example: [0, 90, 0, 90, 0, 90, 0, 90]
        model_pos = list(joints_pos)
        try:
            joints_pos = [p + 360 * k for p, k in zip(joints_pos, self.turn_offsets)]
            # If record is true, the 9th element is set to value 2. Else 0.
            # Two decimals (a servo tick is 0.088 deg): str() of a computed angle
            # such as 123.38719999999999 would push the command past one packet.
            cmd = ",".join(f"{p:.2f}" for p in joints_pos) + f",{record*2}," + f"{dur}," + f"{int(self.torque_on)};"
            if len(cmd) - 1 > MAX_COMMAND_CHARS:
                return False
            self.serialHandler.write(cmd.encode())
        except:
            return False
        for listener in self.listeners:
            listener(model_pos, dur)
        return True
    
    def move_mirror(self, joint_pos, dur = 0):
        # Expects a pair of pos for one leg, which will be mirrored 4times.
        mirrored_pos = []
        for i in range(4):
            mirrored_pos.append(joint_pos[0])
            mirrored_pos.append(joint_pos[1])
        return self.move_all(mirrored_pos, dur, False)
    
    def bulkread(self, addr, len = 4):
        value = [0 for i in range(8)]
        return value, True
    
    def joint_read4(self, joint, addr):
        value = 10
        return value
    
    def joint_read2(self, joint, addr):
        value = 10
        return value

    def check_voltage(self):
        voltage = 3.7
        return voltage

    def dxl2deg(self, angle_dxl):
        # Dynamixel joint 0 to 360 deg is 0 to 4096
        friendly_per_dxl = 360.0 / 4096.0 / self.GEAR_RATIO
        angle_friendly = (angle_dxl - self.ZERO_OFFSET) * friendly_per_dxl
        return angle_friendly

    def deg2dxl(self, angle_friendly):
        # Dynamixel joint 0 to 360 deg is 0 to 4096
        friendly_per_dxl = 360.0 / 4096.0 / self.GEAR_RATIO
        angle_dxl = int(angle_friendly / friendly_per_dxl + 0.5) + \
                    self.ZERO_OFFSET
        return angle_dxl
    
    #-------------------#
    # Private Functions #
    #-------------------#
    
    def _set_profile(self, dur_ms):
        return