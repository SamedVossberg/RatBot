"""Live read-out of the robot's BNO085 IMU, through the controller dongle.

The robot streams the sensor's attitude, angular rate and acceleration over
ESP-NOW while asked to (special command 13, reply TAG_IMU; see espnow.py and
firmware/ratbot_robot/include/imuLink.h). This window shows:

- the 3D model of the robot, turned the way the IMU reads, held above the floor;
- roll, pitch and yaw over the last 10 s, each on its own scale;
- the latest numbers, the stream's rate and the samples lost on the way.

Angles use the model's axes: x to the nose, y to the left, z up, turned in
the order yaw, pitch, roll. Roll is about x (+ lowers the right side), pitch
about y (+ lowers the nose, as in robot_view), yaw about z (+ turns the nose
left). Roll and pitch are measured against gravity. Yaw starts at 0 and drifts
slowly: the sensor's game rotation vector leaves the magnetometer out, which
the servo motors next to it would disturb.

The sensor's axes are printed on the breakout. If it is not mounted with x
to the nose and z up, give --mount-yaw (where its x points, in degrees to the
left of the nose) and --flip (chip side down). L takes the robot's present
pose as level, so a slightly tilted mounting reads 0; R undoes that.

    python ratbot/imu_view.py [port] [--rate 50] [--mount-yaw DEG] [--flip]

The control GUI needs the same port, so close it first.
"""

import argparse
import math
import sys
import time
from collections import deque

IDENTITY = (1.0, 0.0, 0.0, 0.0)
HISTORY_S = 10.0
RENEW_S = 1.0               # the robot stops streaming 3 s after the last request
SILENT_S = 2.0              # no reply this long: say what to check
MAX_RATE = 50
ROLL_PITCH_SCALES = (10, 30, 90, 180)   # deg; the smallest that holds the last 10 s
ACCURACY = ('unreliable', 'low', 'medium', 'high')
G = 9.80665
# How the breakout sits on the robot, for this viewer and the control GUI's
# IMU read-out (I). The viewer's --mount-yaw and --flip override it.
MOUNT_YAW_DEG = 0.0
MOUNT_FLIP = False

WINDOW_SIZE = (1280, 800)
VIEW_RECT = (20, 20, 800, 480)
READOUT_RECT = (840, 20, 420, 480)
CHART_TOP, CHART_HEIGHT, CHART_WIDTH = 520, 214, 400


# --- quaternions (w, x, y, z) -------------------------------------------------
def quat_multiply(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def quat_conjugate(q):
    return (q[0], -q[1], -q[2], -q[3])


def quat_normalize(q):
    norm = math.sqrt(sum(c * c for c in q))
    return IDENTITY if norm == 0.0 else tuple(c / norm for c in q)


def about(axis, deg):
    """Turn of ``deg`` about the unit axis x, y or z."""
    half = math.radians(deg) / 2.0
    q = [math.cos(half), 0.0, 0.0, 0.0]
    q['xyz'.index(axis) + 1] = math.sin(half)
    return tuple(q)


def rotate(q, v):
    """Vector v turned by q."""
    w, x, y, z = quat_multiply(quat_multiply(q, (0.0,) + tuple(v)), quat_conjugate(q))
    return (x, y, z)


def roll_pitch_yaw(q):
    """Degrees, Z-Y-X: q = about z (yaw), then y (pitch), then x (roll)."""
    w, x, y, z = q
    sin_pitch = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    return (math.degrees(math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))),
            math.degrees(math.asin(sin_pitch)),
            math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))))


def mount_rotation(yaw_deg=0.0, flip=False):
    """Body from sensor, for a sensor lying flat with its x ``yaw_deg`` left
    of the nose, chip side down if ``flip``."""
    turned = about('z', yaw_deg)
    return quat_multiply(turned, about('x', 180.0)) if flip else turned


class Attitude:
    """The robot's attitude from the sensor's: mounting, level and heading taken off."""

    def __init__(self, mount=IDENTITY):
        self.mount = quat_normalize(mount)
        self.level_fix = IDENTITY      # body side: the mounting's small tilt
        self.levelled = False
        self.heading = None            # world side: yaw at the first reading
        self.raw = None

    def body(self, sensor_quat):
        """World-from-body attitude for a world-from-sensor reading."""
        self.raw = quat_multiply(quat_normalize(sensor_quat), quat_conjugate(self.mount))
        if self.heading is None:
            self.heading = roll_pitch_yaw(quat_multiply(self.raw, self.level_fix))[2]
        return quat_normalize(quat_multiply(about('z', -self.heading),
                                            quat_multiply(self.raw, self.level_fix)))

    def vector(self, sensor_vector):
        """A vector in the sensor's axes, in the robot's."""
        return rotate(quat_multiply(quat_conjugate(self.level_fix), self.mount), sensor_vector)

    def take_level(self):
        """The last reading becomes roll 0, pitch 0, yaw 0. False before any."""
        if self.raw is None:
            return False
        yaw = roll_pitch_yaw(self.raw)[2]
        self.level_fix = quat_multiply(quat_conjugate(self.raw), about('z', yaw))
        self.levelled = True
        self.heading = yaw
        return True

    def clear_level(self):
        self.level_fix = IDENTITY
        self.levelled = False
        self.heading = None            # yaw restarts at 0 with the next reading


class ImuStream:
    """IMU replies as they arrive: the latest reading, the last 10 s, rate and losses."""

    def __init__(self, attitude, started=None):
        self.attitude = attitude
        self.started = time.monotonic() if started is None else started
        self.history = deque()         # (time, roll, pitch, yaw)
        self.arrivals = deque()
        self.reply = None              # latest TAG_IMU reply
        self.body = None               # latest world-from-body attitude
        self.angles = None             # its roll, pitch, yaw
        self.gyro = None               # deg/s, robot axes
        self.accel = None              # m/s^2, robot axes
        self.dropped = 0
        self.last_arrival = None
        self._sequence = None

    def add(self, reply, now):
        if self._sequence is not None:
            gap = (reply['sequence'] - self._sequence - 1) % 65536
            if gap < 1000:             # a larger jump is the robot restarting
                self.dropped += gap
        self._sequence = reply['sequence']
        self.reply = reply
        self.last_arrival = now
        self.arrivals.append(now)
        if reply['fresh']:
            self.body = self.attitude.body(reply['quat'])
            self.angles = roll_pitch_yaw(self.body)
            self.gyro = tuple(math.degrees(v) for v in self.attitude.vector(reply['gyro']))
            self.accel = self.attitude.vector(reply['accel'])
            self.history.append((now,) + self.angles)
        self.trim(now)

    def trim(self, now):
        while self.history and self.history[0][0] < now - HISTORY_S:
            self.history.popleft()
        while self.arrivals and self.arrivals[0] <= now - 1.0:
            self.arrivals.popleft()

    def rate(self):
        """Replies in the last second."""
        return len(self.arrivals)

    def live(self, now):
        """Fresh readings are arriving."""
        return (self.reply is not None and now - self.last_arrival <= SILENT_S
                and self.reply['found'] and self.reply['fresh'])

    def status(self, now, started):
        """One line on how the stream is doing."""
        if self.reply is None:
            if now - started < SILENT_S:
                return 'Asking the robot for IMU readings...'
            return 'No IMU replies. Is the robot on, paired, and running the IMU firmware?'
        if now - self.last_arrival > SILENT_S:
            return 'The robot stopped replying.'
        if not self.reply['found']:
            return 'The robot finds no BNO085 at 0x4A on J9. Check the cable.'
        if not self.reply['fresh']:
            return 'The BNO085 answers but sends no readings.'
        return f'{self.rate()} readings/s, {self.dropped} lost'


def roll_pitch_scale(history, column):
    peak = max((abs(sample[column]) for sample in history), default=0.0)
    return next((s for s in ROLL_PITCH_SCALES if peak <= s), ROLL_PITCH_SCALES[-1])


# --- drawing ------------------------------------------------------------------
class ImuWindow:
    """Draws the model, the numbers and the three strip charts."""

    def __init__(self, stream, view, mount_text):
        import pygame
        import eth_theme as eth
        self.pygame, self.eth = pygame, eth
        self.stream, self.view = stream, view
        self.mount_text = mount_text
        self.fonts = {size: pygame.font.Font(None, size) for size in (18, 20, 23, 26, 32, 44)}
        # One hue per angle, the same in the numbers and the charts. ETH bronze,
        # blue and purple, checked for colour-blind separation on the dark panel.
        self.colours = {'Roll': eth.tint(eth.ETH_BRONZE, 88), 'Pitch': eth.tint(eth.ETH_BLUE, 88),
                        'Yaw': eth.tint(eth.ETH_PURPLE, 88)}
        self.view_rect = pygame.Rect(VIEW_RECT)
        self.readout_rect = pygame.Rect(READOUT_RECT)

    def _text(self, window, text, size, colour, position, right=False):
        surface = self.fonts[size].render(text, True, colour)
        x, y = position
        window.blit(surface, (x - surface.get_width(), y) if right else (x, y))

    def render(self, window, now, started):
        eth = self.eth
        window.fill(eth.BACKGROUND)
        self._draw_model(window)
        self._draw_readout(window, now, started)
        notes = {'Roll': '+ right side down', 'Pitch': '+ nose down', 'Yaw': '+ nose left'}
        for i, name in enumerate(('Roll', 'Pitch', 'Yaw')):
            rect = self.pygame.Rect(20 + i * (CHART_WIDTH + 20), CHART_TOP, CHART_WIDTH, CHART_HEIGHT)
            scale = 180 if name == 'Yaw' else roll_pitch_scale(self.stream.history, i + 1)
            self._draw_chart(window, rect, name, notes[name], i + 1, scale, now)
        self.pygame.draw.rect(window, eth.STATUS_BAR, (0, 754, WINDOW_SIZE[0], 46))
        self._text(window, 'L: take this pose as level    R: undo level    '
                   'Drag: turn the view    Scroll: zoom    Esc: quit', 26, eth.TEXT_ON_ACCENT, (24, 767))

    def _draw_model(self, window):
        eth, rect = self.eth, self.view_rect
        frame = self.view.surface() if self.view is not None else None
        if frame is None:
            self.pygame.draw.rect(window, eth.PANEL, rect, border_radius=8)
            problem = (self.view.error if self.view is not None and self.view.error
                       else 'Install mujoco (pip install mujoco) to see the 3D model.')
            self._text(window, problem, 23, eth.TEXT_SECONDARY, (rect.x + 28, rect.centery))
        else:
            window.blit(frame, rect.topleft)
        self._text(window, 'MUJOCO MODEL', 18, eth.ACCENT, (rect.x + 28, rect.y + 23))
        self._text(window, 'Turned as the IMU reads', 32, eth.TEXT_PRIMARY, (rect.x + 28, rect.y + 45))
        self._text(window, 'Held above the floor, which stays level', 20, eth.TEXT_MUTED,
                   (rect.x + 28, rect.y + 77))

    def _draw_readout(self, window, now, started):
        eth, stream = self.eth, self.stream
        rect = self.readout_rect
        x, y = rect.x + 24, rect.y
        self.pygame.draw.rect(window, eth.PANEL, rect, border_radius=8)
        self._text(window, 'IMU', 18, eth.ACCENT, (x, y + 23))
        self._text(window, 'BNO085 on J9', 32, eth.TEXT_PRIMARY, (x, y + 45))
        status = stream.status(now, started)
        for line, part in enumerate(_wrap(status, 44)):
            self._text(window, part, 20, eth.TEXT_SECONDARY, (x, y + 80 + line * 20))
        for row, name in enumerate(('Roll', 'Pitch', 'Yaw')):
            top = y + 130 + row * 52
            self.pygame.draw.rect(window, self.colours[name], (x, top + 4, 4, 30), border_radius=2)
            self._text(window, name, 26, eth.TEXT_SECONDARY, (x + 16, top + 10))
            value = '--' if stream.angles is None else f'{stream.angles[row]:+.1f}°'
            self._text(window, value, 44, eth.TEXT_PRIMARY, (rect.right - 24, top + 2), right=True)
        top = y + 300
        self._text(window, 'ANGULAR RATE, DEG/S', 18, eth.ACCENT, (x, top))
        self._text(window, _xyz(stream.gyro, '{:+.0f}'), 23, eth.TEXT_PRIMARY, (x, top + 22))
        top += 58
        self._text(window, 'ACCELERATION, M/S²', 18, eth.ACCENT, (x, top))
        accel = _xyz(stream.accel, '{:+.2f}')
        if stream.accel is not None:
            accel += f'    |a| {math.sqrt(sum(a * a for a in stream.accel)) / G:.2f} g'
        self._text(window, accel, 23, eth.TEXT_PRIMARY, (x, top + 22))
        reply = stream.reply
        accuracy = ACCURACY[min(reply['accuracy'], 3)] if reply else '--'
        level = 'taken' if stream.attitude.levelled else 'not taken'
        self._text(window, f'Accuracy {accuracy}.  Level {level}.', 20, eth.TEXT_MUTED, (x, top + 64))
        self._text(window, self.mount_text, 20, eth.TEXT_MUTED, (x, top + 86))

    def _draw_chart(self, window, rect, name, note, column, scale, now):
        pygame, eth = self.pygame, self.eth
        pygame.draw.rect(window, eth.PANEL, rect, border_radius=8)
        colour = self.colours[name]
        pygame.draw.rect(window, colour, (rect.x + 16, rect.y + 19, 14, 3), border_radius=1)
        self._text(window, name, 23, eth.TEXT_PRIMARY, (rect.x + 38, rect.y + 13))
        self._text(window, note, 18, eth.TEXT_MUTED, (rect.x + 38 + self.fonts[23].size(name)[0] + 10,
                                                      rect.y + 16))
        plot = pygame.Rect(rect.x + 48, rect.y + 44, rect.width - 64, rect.height - 74)
        for fraction in (1.0, 0.5, 0.0, -0.5, -1.0):
            y = plot.centery - fraction * plot.height / 2
            pygame.draw.line(window, eth.PANEL_RULE if fraction == 0.0 else eth.GRID,
                             (plot.x, y), (plot.right, y), 1)
            if fraction in (1.0, 0.0, -1.0):
                label = f'{fraction * scale:+.0f}' if fraction else '0'
                self._text(window, label, 18, eth.TEXT_MUTED, (plot.x - 8, y - 6), right=True)
        for seconds in (10, 5, 0):
            x = plot.right - seconds / HISTORY_S * plot.width
            label = 'now' if seconds == 0 else f'-{seconds} s'
            width = self.fonts[18].size(label)[0]
            self._text(window, label, 18, eth.TEXT_MUTED, (min(x - width / 2, plot.right - width), plot.bottom + 8))
        points, previous = [], None
        for sample in self.stream.history:
            value = sample[column]
            point = (plot.right - (now - sample[0]) / HISTORY_S * plot.width,
                     plot.centery - max(-1.0, min(1.0, value / scale)) * plot.height / 2)
            # Yaw wraps at +-180: lift the pen instead of crossing the chart.
            if previous is not None and abs(value - previous) > 180.0:
                _polyline(window, colour, points)
                points = []
            points.append(point)
            previous = value
        _polyline(window, colour, points)


def _polyline(window, colour, points):
    import pygame
    if len(points) > 1:
        pygame.draw.lines(window, colour, False, points, 2)


def _xyz(values, form):
    if values is None:
        return 'x --    y --    z --'
    return '    '.join(f'{axis} {form.format(v)}' for axis, v in zip('xyz', values))


def _wrap(text, width):
    lines, line = [], ''
    for word in text.split():
        if line and len(line) + 1 + len(word) > width:
            lines.append(line)
            line = word
        else:
            line = f'{line} {word}' if line else word
    return lines + [line] if line else lines


def read_replies(q8):
    """Every tagged reply waiting on the serial line."""
    from espnow import decode_reply, parse_values
    replies = []
    try:
        while q8.serialHandler.in_waiting > 0:
            values = parse_values(q8.serialHandler.readline())
            reply = decode_reply(values) if values else None
            if reply:
                replies.append(reply)
    except (ValueError, UnicodeError, TypeError):
        pass
    return replies


def main(argv=None):
    parser = argparse.ArgumentParser(description='RatBot IMU read-out')
    parser.add_argument('com_port', nargs='?', help='controller port (auto-detected if left out)')
    parser.add_argument('--rate', type=int, default=MAX_RATE, help=f'readings per second, 1 to {MAX_RATE}')
    parser.add_argument('--mount-yaw', type=float, default=MOUNT_YAW_DEG,
                        help="where the sensor's x axis points, degrees left of the nose")
    parser.add_argument('--flip', action=argparse.BooleanOptionalAction, default=MOUNT_FLIP,
                        help='the sensor is mounted chip side down')
    args = parser.parse_args(argv)

    import pygame
    from espnow import q8_espnow
    from helpers import XiaoPortFinder
    from leg_designs import design_for
    from robot_view import RobotView

    port = args.com_port or XiaoPortFinder.find()
    if port is None:
        sys.exit('No ESP32C3 controller found. Plug in the dongle or name its port.')
    rate = max(1, min(MAX_RATE, args.rate))
    q8 = q8_espnow(port)

    pygame.init()
    window = pygame.display.set_mode(WINDOW_SIZE)
    pygame.display.set_caption('RatBot - IMU')
    clock = pygame.time.Clock()
    view = RobotView.create(design_for('BIOMIMETIC'), size=VIEW_RECT[2:])
    if view is not None:
        view.camera['distance'] = 0.36         # the body floats higher than it stands
    face = 'chip side down' if args.flip else 'chip side up'
    mount_text = f"Sensor x {args.mount_yaw:g}° left of the nose, {face}."
    stream = ImuStream(Attitude(mount_rotation(args.mount_yaw, args.flip)))
    screen = ImuWindow(stream, view, mount_text)

    started = last_request = time.monotonic()
    q8.stream_imu(rate)
    drag = None
    try:
        running = True
        while running:
            now = time.monotonic()
            if now - last_request >= RENEW_S:
                q8.stream_imu(rate)
                last_request = now
            for reply in read_replies(q8):
                if reply['kind'] == 'imu':
                    stream.add(reply, now)
            stream.trim(now)
            if view is not None and stream.body is not None:
                view.attitude(stream.body)

            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    if event.key in (pygame.K_ESCAPE, pygame.K_q):
                        running = False
                    elif event.key == pygame.K_l:
                        stream.attitude.take_level()
                        stream.history.clear()
                    elif event.key == pygame.K_r:
                        stream.attitude.clear_level()
                        stream.history.clear()
                elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1 \
                        and screen.view_rect.collidepoint(event.pos):
                    drag = event.pos
                elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
                    drag = None
                elif event.type == pygame.MOUSEMOTION and drag is not None and view is not None:
                    view.orbit(event.pos[0] - drag[0], event.pos[1] - drag[1])
                    drag = event.pos
                elif event.type == pygame.MOUSEWHEEL and view is not None:
                    view.zoom(event.y)

            screen.render(window, now, started)
            pygame.display.flip()
            clock.tick(60)
    finally:
        try:
            q8.stream_imu(0)
        except Exception:
            pass
        if view is not None:
            view.close()
        pygame.quit()


if __name__ == '__main__':
    main()
