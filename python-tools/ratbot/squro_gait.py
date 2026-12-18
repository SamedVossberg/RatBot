"""Trot gaits for the biomimetic (SQuRo) legs: the forward gaits G steps
through, and the backward and turning trot that every one of them uses.

The trots follow the Q8 trot (gait_generator.generate_trot_trajectories):
each foot swings forward on a sine-shaped lift, then pushes back flat along
the ground; FL with BR and FR with BL move together, the two pairs half a
cycle apart; and turning on the spot runs the left and right sides in opposite
directions.

They are built per leg: each foot path is centred on that leg's own stance and
turned into joint angles with that leg's own solver. The stride window can be
moved off the CAD stance - front feet further forward, hind feet further back -
which lengthens the support base and, above all, moves the front and hind legs
of each side apart.

The robot stands and walks at one height (STAND_*), 6 mm above the CAD
stance, with every elbow and knee pivot 35 mm clear of the floor: at 46 mm the
front elbows took the robot's weight. Both gaits are centred on the standing
stance, feet spread a little to the stride centres, so nothing is lower while
walking than while standing and starting to walk does not slide the feet.
Height costs stride: the straighter a leg stands, the sooner its knee
parallelogram nears a change point as the foot reaches forward.

That spacing is what limits a long stride. Front and hind legs of one side swing
in the same plane, half a cycle apart, so a long stride carries the front leg's
hip pushrod and the hind leg's forward-reaching knee pushrod towards each other.
Reaching further forward and back helps only so far: beyond about 16 mm each
leg nears its own parallelogram change point.

Every frame of every direction of every gait must keep, with margin for loose
screws and overshoot:

    MIN_LEG_GAP            18 mm between any front and hind part of one side,
                           centreline to centreline, in side view; the CAD puts
                           some parts in different layers, but play can tilt them
    CHANGE_POINT_MARGIN    25 deg from any parallelogram change point
    MIN_FOLD               40 deg between humerus/femur and ulna
    MIN_CLEARANCE          20 mm between the elbow/knee pivot and the floor; the
                           joint itself and sag under load take up part of it
                           (at 11 mm the front elbows carried the robot)
    MAX_JOINT_SPEED       800 deg/s, about a third of the XL330-M077's no-load
                           speed, including the wrap back to frame 0

and the inverse kinematics must stay on the leg's own branch. A gait that fails
any of these refuses to load and says why.

G selects the forward gait: the slow and fast trots, then the learned gaits
(LEARNED, TableProfile), tables of joint frames exported from the
reinforcement-learning training, quietest first and fastest last. Whichever
gait is selected, walking backward (S) plays a trot of its own, REVERSE, and
turning on the spot (A, D) and curving (Q, E) play tables of their own
(TURN_FILE). The legs only move fore and aft,
so turning slides the stance feet sideways and takes a quick, springy gait,
and so does walking backward on this robot. On the full MuJoCo model
(gait_sim.py) the slow trot hardly walks backward (-1 to 10 mm/s) and does not
turn (0 to 2 deg/s), the fast trot's backward speed falls to 35 mm/s on some
floors and servo stiffnesses, and the learned gaits only walk forward (their
tables replayed backwards drift sideways or fall). REVERSE was picked from 185
safe trots simulated on that model, by its worst result over servo stiffness
and foot friction, and the turning tables by a search on that model; see their
comments.

A change of direction while walking is handed over where the two directions'
trajectories meet (direction_switches) when one trot plays both, never as a
jump between them: every frame sent is then a checked one, and no step is
larger than the gait's own. Between directions played by different gaits
(forward with the fast trot, then backward) the robot passes through the
standing pose: it eases to standing, then eases into the new direction, as
from a stop.
"""

import json
import math
import os
import sys
import time

from leg_detection import wrap

# Shoulder-crank axis (A) of each leg along the body, nose towards -x (CAD:
# front pair at -50 / -30.5 mm, hind pair at +30.5 / +50 mm).
SHOULDER_AXIS_X = (-30.5, -30.5, 50.0, 50.0)

MIN_LEG_GAP = 18.0
CHANGE_POINT_MARGIN = 25.0
MIN_FOLD = 40.0
MIN_CLEARANCE = 20.0
MAX_JOINT_SPEED = 800.0
STANCE_DEPTH = 64.213      # ground below the servo axes in the CAD stance (mm)
# Standing and walking stance: the ground 70 mm below the servo axes, front
# feet 12 mm ahead of the CAD stance and hind feet 10 mm behind it (the fast
# trot's stride centres). Standing there the front and hind legs of a side are
# 38 mm apart and the elbow/knee pivots 36 mm above the floor.
STAND_DEPTH = 70.0
STAND_REACH_FRONT = 12.0
STAND_REACH_HIND = 10.0

DIRECTIONS = ('f', 'b', 'l', 'r')
# Keyboard and joystick directions these trots do not have fall back, as in
# GaitManager: diagonals to straight ahead or back.
FALLBACK = {'fl': 'f', 'fr': 'f', 'fl_0.75': 'f', 'fl_0.5': 'f', 'fr_0.75': 'f', 'fr_0.5': 'f',
            'bl': 'b', 'br': 'b', 'bl_0.75': 'b', 'bl_0.5': 'b', 'br_0.75': 'b', 'br_0.5': 'b'}
LEGS = ('FL', 'FR', 'BL', 'BR')
SEGMENTS = (('A', 'P1'), ('P1', 'P2'), ('B', 'Q1'), ('Q1', 'Q2'),
            ('B', 'E'), ('E', 'Q2'), ('E', 'F'))


class GaitProfile:
    def __init__(self, key, title, stride, lift, swing, stance, frame_ms, ease_ms,
                 reach_front, reach_hind, depth=STANCE_DEPTH):
        self.key, self.title = key, title
        self.depth = depth                                 # ground below the servo axes (mm)
        self.stride, self.lift = stride, lift              # mm
        self.swing, self.stance = swing, stance            # frames in the air / on the ground
        self.frame_ms, self.ease_ms = frame_ms, ease_ms
        self.reach_front = reach_front                     # mm forward of the front stance
        self.reach_hind = reach_hind                       # mm behind the hind stance

    @property
    def cycle_s(self):
        return (self.swing + self.stance) * self.frame_ms / 1000.0

    @property
    def speed(self):
        """Body speed in mm/s: one stride per stance phase."""
        return self.stride / (self.cycle_s * self.stance / (self.swing + self.stance))


# Slow test trot: short stride, long cycle, on the standing stance.
SLOW = GaitProfile('TROT', 'slow trot', stride=16.0, lift=8.0, swing=16, stance=32,
                   frame_ms=40, ease_ms=400, reach_front=STAND_REACH_FRONT,
                   reach_hind=STAND_REACH_HIND, depth=STAND_DEPTH)
# Fast trot: 32 mm stride with the feet lifted 22 mm, on the standing stance.
# A short stance share (11 of 20 frames, still over half, so both pairs touch
# down together briefly) and a 0.40 s cycle give 145 mm/s. Found by a sweep
# over stride, lift, reach, height and timing: at least 1.4 mm above the
# leg-gap margin, 4 deg above the change-point margin and 40 deg/s under the
# joint-speed limit. Higher stances cost stride and then lift (72 mm: 32 mm
# stride, 20 mm lift); lower ones gain stride (64 mm: 36 mm at 164 mm/s).
FAST = GaitProfile('TROT_FAST', 'fast trot', stride=32.0, lift=22.0, swing=9, stance=11,
                   frame_ms=20, ease_ms=500, reach_front=STAND_REACH_FRONT,
                   reach_hind=STAND_REACH_HIND, depth=STAND_DEPTH)
PROFILES = (SLOW, FAST)
# Walking backward and turning on the spot, whatever gait G selects: a quick
# trot on the standing stance, 34 mm stride lifted 20 mm, 0.36 s cycle with
# 10 of 18 frames on the ground. Picked from 185 safe trots simulated on
# the full MuJoCo model (gait_sim.py) for its worst case over servo stiffness
# and foot friction, then checked over stiffness x1, x1.5 and x2 and friction
# 0.4, 0.6, 0.8 and 1.2: it backs up at 105 to 141 mm/s in every case (the
# fast trot: 35 to 107), straight (under 5 mm/s sideways), and turns at 10 to
# 44 deg/s either way (the fast trot: 8 to 33). Turning is slowest on a grippy
# floor, where the stance feet have to slide sideways.
REVERSE = GaitProfile('REVERSE', 'backward and turning trot', stride=34.0, lift=20.0, swing=8,
                      stance=10, frame_ms=20, ease_ms=500, reach_front=STAND_REACH_FRONT,
                      reach_hind=STAND_REACH_HIND, depth=STAND_DEPTH)
# Turning on the spot when the turning tables do not load: REVERSE plays both
# turns too, handing over between them and backward where the feet meet.
TURN = REVERSE
OTHER_DIRECTIONS = {'b': REVERSE, 'l': TURN, 'r': TURN}
# Turning on the spot (A, D) and curving (Q, E), whichever gait is selected:
# one cycle of joint frames each, at 200 Hz, played like the learned gaits.
# Found by a cross-entropy search over open-loop gaits on the full MuJoCo model
# (gait_sim.py): signed stride, phase per leg, cycle, stance share, lift,
# height and reach, scored by the slowest turn over servo stiffness x0.8 to
# x1.5 and foot friction 0.6 to 1.2, with no joint commanded faster than the
# servos can follow. Turning is limited by how stiff the servos are: over
# friction 0.4 to 1.2 the spin turns at 44 to 52 deg/s at x1 (REVERSE: 10 to
# 25) and 24 to 34 at x0.8 (REVERSE: 3 to 16), and the curve at 61 to 73 deg/s
# on a radius of about 16 cm at x1. See the python-tools README.
# Each file holds a side's spin (vx 0.0) and curve (CURVE_VX).
TURN_FILE = 'ratbot_turn_{}.json'
CURVE_VX = 0.2

# Learned gaits, played after the two trots: (file in gaits/, command speed in
# m/s, title). The tables come from robot/rl/tools/ratbot_gait.py; the quiet
# run's gaits land softest, the ninth run's walk fastest (0.60 m/s on the full
# MuJoCo model). See the python-tools README.
LEARNED = (
    ('ratbot_gait_quiet_7999.json', 0.10, 'learned quiet trot'),
    ('ratbot_gait_quiet_7999.json', 0.15, 'learned quiet trot'),
    ('ratbot_gait_quiet_7999.json', 0.20, 'learned quiet trot'),
    ('ratbot_gait_run9_7999.json', 0.30, 'learned trot'),
    ('ratbot_gait_run9_7999.json', 0.40, 'learned trot'),
    ('ratbot_gait_run9_7999.json', 0.60, 'learned trot'),
)
# Next to this file, or in the executable's bundle (ratbot_build.spec).
GAIT_DIR = os.path.join(getattr(sys, '_MEIPASS', os.path.dirname(os.path.abspath(__file__))), 'gaits')
# The servo gain the tables were trained for; q8Dynamixel::setProfile writes
# Position P Gain 400 with every profile change.
TABLE_P_GAIN = 400
# Least time between two learned-gait frames sent, ms. 0 sends every new frame
# (200 Hz). The controller dongle forwards one command per 4 ms (250 a second),
# so if the link lags, raise this to 10 or 20: training held each target for
# 20 ms, so 50 Hz is still what the policy saw.
TABLE_SEND_MS = 0.0
# Seconds over which a learned gait grows from standing to its full swing
# (TableProfile.ramp). A table is one cycle of a gait already at speed: played
# at full swing from standing, its stance feet sweep back at up to 0.6 m/s
# under a body at rest, and the robot pitches and rolls for the first 3 to 5
# strides. On the full MuJoCo model (gait_sim) that start turned the body at up
# to 4 times its rate while walking, and once tipped the 0.60 m/s gait over;
# grown over 0.6 to 1.0 s it starts no rougher than it walks, at either servo
# stiffness.
TABLE_RAMP_S = 0.8


class TableProfile:
    """A learned gait: one cycle of joint frames, played open loop, forward.

    The policies behind the tables saw only the speed command and a gait clock,
    so a table needs nothing back from the robot: no IMU, no servo readings.
    They were trained with the servos' profile off and their targets leading
    the lagging servos, so the frames go out as they are (move time 0) and the
    clock picks the frame: a slow GUI loop or a lost packet skips a frame
    instead of slowing the gait. Training held each target for 20 ms, so a
    skipped 5 ms frame stays well inside what the policy saw.

    ``ramp`` is how the gait starts (TABLE_RAMP_S): the cycle in its own phase,
    each joint swinging about its mean over the cycle, from not at all to its
    full swing. ``ramp[0]`` is that mean pose, where the ease from standing
    ends; after the ramp the clock carries on into the table itself. The
    turning tables have none (``ramp=False``): their search scored them
    starting at full swing, and they ease straight to frame 0.
    """

    def __init__(self, filename, vx, title, ease_ms=500, directory=GAIT_DIR, ramp=True):
        with open(os.path.join(directory, filename)) as f:
            table = json.load(f)
        if table.get('p_gain') != TABLE_P_GAIN:
            raise ValueError(f'{filename} was trained for P gain {table.get("p_gain")}, '
                             f'the firmware writes {TABLE_P_GAIN}')
        gait = next((g for g in table['gaits'] if abs(g['vx'] - vx) < 1e-6), None)
        if gait is None:
            raise ValueError(f'{filename} has no {vx:.2f} m/s gait')
        self.key = f'{os.path.splitext(filename)[0]}@{vx:.2f}'
        self.title = title
        self.frames = [[float(a) for a in frame] for frame in gait['frames']]
        self.frame_ms = 1000.0 / table['rate_hz']
        self.ease_ms = ease_ms
        self.cycle_s = len(self.frames) * self.frame_ms / 1000.0
        self.speed = 1000.0 * gait['full_model']['vx']      # mm/s, open loop on the full model
        self.turn_rate = gait['full_model'].get('wz', 0.0)  # rad/s, left positive, likewise
        self.stride = round(self.speed * self.cycle_s, 1)   # mm the body travels per cycle
        self.warnings = []                                  # filled by build_table
        self.ramp = ramp_in(self.frames, self.frame_ms) if self.frames and ramp else []


def ramp_in(frames, frame_ms):
    """TableProfile.ramp: TABLE_RAMP_S of the cycle, every joint's swing about
    its mean grown on a smoothstep from nothing to the full table."""
    count = max(1, round(TABLE_RAMP_S * 1000.0 / frame_ms))
    mean = [sum(frame[j] for frame in frames) / len(frames) for j in range(len(frames[0]))]
    ramp = []
    for k in range(count):
        s = k / count
        share = s * s * (3.0 - 2.0 * s)
        ramp.append([m + share * (a - m) for m, a in zip(mean, frames[k % len(frames)])])
    return ramp


def foot_path(stance, sign, profile=SLOW):
    """One cycle of foot positions; sign +1 walks forward, -1 backward."""
    x0, y0 = stance
    x = x0 - sign * profile.stride / 2
    path = []
    for i in range(profile.swing):
        x += sign * profile.stride / profile.swing
        path.append((x, y0 - math.sin((i + 1) * math.pi / profile.swing) * profile.lift))
    for _ in range(profile.stance):
        x -= sign * profile.stride / profile.stance
        path.append((x, y0))
    return path


def walking_stance(solver, leg, profile):
    """The leg's foot reference while walking: shifted by the gait's reach
    (front forward, hind back) and set for the gait's walking height."""
    x0 = solver.spec.stance[0]
    y0 = profile.depth - solver.contact_radius
    return (x0 + profile.reach_front, y0) if leg < 2 else (x0 - profile.reach_hind, y0)


def standing_positions(design):
    """The pose the robot stands in, FL FR BL BR: every foot on the ground at
    the centre of its stride (STAND_*)."""
    positions = []
    for leg, solver in enumerate(design.leg_solvers()):
        x = solver.spec.stance[0] + (STAND_REACH_FRONT if leg < 2 else -STAND_REACH_HIND)
        q1, q2, ok = solver.ik_solve(x, STAND_DEPTH - solver.contact_radius)
        if not ok:
            raise ValueError(f'{LEGS[leg]} cannot reach its standing position')
        positions += [float(q1), float(q2)]
    return positions


# --- margins ---------------------------------------------------------------

def _point_segment(p, a, b):
    bx, by = b[0] - a[0], b[1] - a[1]
    length = bx * bx + by * by
    t = 0.0 if length == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * bx + (p[1] - a[1]) * by) / length))
    return math.hypot(p[0] - a[0] - t * bx, p[1] - a[1] - t * by)


def _segment_distance(p, q, r, s):
    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    if cross(r, s, p) * cross(r, s, q) < 0 and cross(p, q, r) * cross(p, q, s) < 0:
        return 0.0
    return min(_point_segment(p, r, s), _point_segment(q, r, s),
               _point_segment(r, p, q), _point_segment(s, p, q))


def _in_body(leg, point):
    return (SHOULDER_AXIS_X[leg] - point[0], point[1])


def leg_gap(front_pivots, hind_pivots, front_pad_radius):
    """Closest approach between a front and a hind leg of one side, in mm."""
    f = {k: _in_body(0, v) for k, v in front_pivots.items()}
    h = {k: _in_body(2, v) for k, v in hind_pivots.items()}
    parts = min(_segment_distance(f[a], f[b], h[c], h[d]) for a, b in SEGMENTS for c, d in SEGMENTS)
    # The front foot is a round pad: its rim, not its centre, can touch.
    pad = min(_point_segment(f['F'], h[c], h[d]) for c, d in SEGMENTS) - front_pad_radius
    return min(parts, pad)


def margins(design, frames, frame_ms, depth=STANCE_DEPTH):
    """The worst value of every margin over a cyclic list of frames.

    ``depth`` is where the ground is (below the servo axes) for this gait.
    """
    solvers = design.leg_solvers()
    worst = {'gap': math.inf, 'change': math.inf, 'fold': math.inf,
             'clearance': math.inf, 'speed': 0.0}
    for index, frame in enumerate(frames):
        pivots = [s.pivots(*frame[i * 2: i * 2 + 2]) for i, s in enumerate(solvers)]
        for front, hind in ((0, 2), (1, 3)):
            worst['gap'] = min(worst['gap'],
                               leg_gap(pivots[front], pivots[hind], solvers[front].contact_radius))
        for leg, solver in enumerate(solvers):
            q1, q2 = frame[leg * 2: leg * 2 + 2]
            p = pivots[leg]
            worst['change'] = min(worst['change'], *[abs(wrap(v)) for v in
                                                      (q2, q2 - 180, q1 - q2, q1 - q2 - 180)])
            to_b = math.atan2(p['B'][1] - p['E'][1], p['B'][0] - p['E'][0])
            to_f = math.atan2(p['F'][1] - p['E'][1], p['F'][0] - p['E'][0])
            worst['fold'] = min(worst['fold'], abs(wrap(math.degrees(to_b - to_f))))
            worst['clearance'] = min(worst['clearance'], depth - p['E'][1])
        following = frames[(index + 1) % len(frames)]
        step = max(abs(b - a) for a, b in zip(frame, following))
        worst['speed'] = max(worst['speed'], step / (frame_ms / 1000.0))
    return worst


def check(design, frames, frame_ms, label, depth=STANCE_DEPTH):
    """Raise ValueError naming the first margin these frames break."""
    m = margins(design, frames, frame_ms, depth)
    if m['gap'] < MIN_LEG_GAP:
        raise ValueError(f'{label}: front and hind legs come within {m["gap"]:.1f} mm')
    if m['change'] < CHANGE_POINT_MARGIN:
        raise ValueError(f'{label}: a linkage comes within {m["change"]:.0f} deg of a change point')
    if m['fold'] < MIN_FOLD:
        raise ValueError(f'{label}: an elbow or knee folds to {m["fold"]:.0f} deg')
    if m['clearance'] < MIN_CLEARANCE:
        raise ValueError(f'{label}: an elbow or knee comes within {m["clearance"]:.1f} mm of the floor')
    if m['speed'] > MAX_JOINT_SPEED:
        raise ValueError(f'{label}: a joint needs {m["speed"]:.0f} deg/s')
    return m


# --- building ----------------------------------------------------------------

def _leg_cycle(solver, leg, sign, profile):
    frames = []
    for x, y in foot_path(walking_stance(solver, leg, profile), sign, profile):
        q1, q2, ok = solver.ik_solve(x, y)
        if not ok:
            raise ValueError(f'{profile.title}: {LEGS[leg]} cannot reach its path')
        frames.append((float(q1), float(q2)))
    return frames


def build_trot(design, profile=SLOW):
    """{direction: [8 joint angles per frame]}; raises ValueError if unsafe."""
    solvers = design.leg_solvers()
    half = (profile.swing + profile.stance) // 2
    cycles = {}
    for leg, solver in enumerate(solvers):
        for sign in (+1, -1):
            frames = _leg_cycle(solver, leg, sign, profile)
            cycles[leg, sign] = frames
            cycles[leg, sign, 'shifted'] = frames[half:] + frames[:half]
    # Per direction, the stride sign of FL, FR, BL, BR; FR and BL run half a
    # cycle behind, exactly as in the Q8 trot.
    signs = {'f': (+1, +1, +1, +1), 'b': (-1, -1, -1, -1),
             'l': (-1, +1, -1, +1), 'r': (+1, -1, +1, -1)}
    trajectories = {}
    for direction, leg_signs in signs.items():
        legs = [cycles[leg, leg_signs[leg]] if leg in (0, 3) else cycles[leg, leg_signs[leg], 'shifted']
                for leg in range(4)]
        frames = [[angle for leg in range(4) for angle in legs[leg][frame]]
                  for frame in range(len(legs[0]))]
        check(design, frames, profile.frame_ms, f'{profile.title} {direction}', profile.depth)
        trajectories[direction] = frames
    return trajectories


def table_margins(design, poses):
    """margins() with the floor at the deepest foot of each pose: a learned
    gait walks at no fixed height. The joint speed it reports does not apply
    to a table (see build_table)."""
    m = margins(design, poses, 1.0)
    solvers = design.leg_solvers()
    clearance = math.inf
    for pose in poses:
        pivots = [s.pivots(*pose[i * 2: i * 2 + 2]) for i, s in enumerate(solvers)]
        ground = max(p['F'][1] + s.contact_radius for p, s in zip(pivots, solvers))
        clearance = min(clearance, ground - max(p['E'][1] for p in pivots))
    m['clearance'] = clearance
    return m


def build_table(design, profile):
    """{'f': frames} for a learned gait; raises ValueError if unsafe.

    Every frame, every frame of the ramp into the gait, and every step of the
    ease from the standing pose to the ramp, must keep each leg on its own
    inverse-kinematics branch (which also refuses a table whose joint order or
    signs differ from the GUI's),
    clear of the change points, and with the elbows and knees clear of the
    floor. The front-hind gap and the fold only warn (profile.warnings): the
    training model has no collision geometry on the pushrods and cranks, so it
    cannot tell whether the legs touch; play such a gait with the robot hanging
    first. MAX_JOINT_SPEED does not apply: the frames are targets that lead the
    servos and go out with no profile; the simulated joints move at 550 to
    960 deg/s.
    """
    frames = profile.frames
    if not frames or any(len(frame) != 8 for frame in frames):
        raise ValueError(f'{profile.title}: every frame needs 8 joint angles')
    solvers = design.leg_solvers()
    home = standing_positions(design)
    ease = [[h + (f - h) * k / 10 for h, f in zip(home, (profile.ramp or frames)[0])] for k in range(1, 10)]
    for what, poses in (('a frame', frames), ('the ramp into the gait', profile.ramp),
                        ('the ease from standing', ease)):
        for pose in poses:
            for leg, solver in enumerate(solvers):
                q1, q2 = pose[leg * 2: leg * 2 + 2]
                a1, a2, ok = solver.ik_solve(*solver.pivots(q1, q2)['F'])
                if not ok or abs(a1 - q1) > 0.5 or abs(a2 - q2) > 0.5:
                    raise ValueError(f'{profile.title}: {what} puts {LEGS[leg]} off its own branch')
        m = table_margins(design, poses)
        if m['change'] < CHANGE_POINT_MARGIN:
            raise ValueError(f'{profile.title}: {what} comes within {m["change"]:.0f} deg of a change point')
        if m['clearance'] < MIN_CLEARANCE:
            raise ValueError(f'{profile.title}: {what} brings an elbow or knee within '
                             f'{m["clearance"]:.1f} mm of the floor')
    profile.warnings = table_warnings(design, frames)
    return {'f': [list(frame) for frame in frames]}


def table_warnings(design, frames):
    """What learned frames break of the trots' leg gap and fold (build_table)."""
    m = table_margins(design, frames)
    warnings = []
    if m['gap'] < MIN_LEG_GAP:
        warnings.append(f'front and hind legs come within {m["gap"]:.1f} mm (the trots keep '
                        f'{MIN_LEG_GAP:g}): try this gait with the robot hanging first')
    if m['fold'] < MIN_FOLD:
        warnings.append(f'an elbow or knee folds to {m["fold"]:.0f} deg (the trots keep {MIN_FOLD:g})')
    return warnings


def direction_switches(trajectories):
    """{(from, to): frames after which walking may turn from one direction to the other}.

    Every direction runs the same foot paths, mirrored for the legs that walk
    the other way, so twice a cycle - one diagonal pair mid-swing, the other
    mid-stance - each foot is where its mirror image is. Handing over after
    such a frame moves no joint further than either direction itself would
    there; elsewhere the next frame could ask for ~70 deg in one step. Raises
    ValueError if two directions never meet.
    """
    def step(a, b):
        return max(abs(x - y) for x, y in zip(a, b))

    n = len(trajectories['f'])
    switches = {}
    for old in DIRECTIONS:
        for new in DIRECTIONS:
            if old == new:
                continue
            frames = set()
            for i in range(n):
                j = (i + 1) % n
                own = max(step(trajectories[old][i], trajectories[old][j]),
                          step(trajectories[new][i], trajectories[new][j]))
                if step(trajectories[old][i], trajectories[new][j]) <= own + 1e-9:
                    frames.add(i)
            if not frames:
                raise ValueError(f'walking {old} never meets walking {new}')
            switches[old, new] = frozenset(frames)
    return switches


class SquroTrot:
    """GaitManager-like driver over the gait profiles, paced by the clock.

    ``profile`` is the gait G selected; it plays forward. ``sources[key]``
    names the gait that plays each direction of it (``others``, by default
    REVERSE and the turning tables), and ``active`` the one playing now.
    """

    def __init__(self, design, clock=None, profiles=None, others=None):
        """``profiles`` defaults to the two trots plus every learned gait that
        loads; one that does not is left out, with the reason in ``refused``,
        and so are the turning tables (TURN plays A and D instead, and Q and E
        walk straight ahead). An unsafe trot still raises ValueError.
        ``turn_warnings``: what the turning tables break of the trots' margins."""
        self.design = design
        self.refused = []
        if profiles is None:
            profiles = list(PROFILES)
            for filename, vx, title in LEARNED:
                try:
                    profiles.append(TableProfile(filename, vx, title))
                except (OSError, ValueError, KeyError) as error:
                    self.refused.append(f'{title} {vx:.2f} m/s: {error}')
        if others is None:
            try:
                others = dict(OTHER_DIRECTIONS)
                for side in ('left', 'right'):
                    others[side[0]] = TableProfile(TURN_FILE.format(side), 0.0, f'turn {side}', ramp=False)
                    others['f' + side[0]] = TableProfile(TURN_FILE.format(side), CURVE_VX, f'curve {side}',
                                                         ramp=False)
                    build_table(design, others[side[0]])
                    build_table(design, others['f' + side[0]])
            except (OSError, ValueError, KeyError) as error:
                self.refused.append(f'turning tables: {error}')
                others = OTHER_DIRECTIONS
        self.turn_warnings = sorted({w for p in others.values() for w in getattr(p, 'warnings', ())})
        built, meets = {}, {}

        def trot(p):
            if p.key not in built:
                built[p.key] = build_trot(design, p)
                meets[p.key] = direction_switches(built[p.key])
            return built[p.key]

        for p in others.values():
            if not isinstance(p, TableProfile):
                trot(p)
        self.profiles, self.trajectories, self.sources, self.switches = [], {}, {}, {}
        for p in profiles:
            sources = dict(others, f=p)
            if isinstance(p, TableProfile):
                try:
                    build_table(design, p)
                except ValueError as error:
                    self.refused.append(str(error))
                    continue
            self.sources[p.key] = sources
            self.trajectories[p.key] = {d: s.frames if isinstance(s, TableProfile) else trot(s)[d]
                                        for d, s in sources.items()}
            # Directions one trot plays hand over where they meet; the others
            # pass through the standing pose (tick).
            self.switches[p.key] = {(a, b): meets[sources[a].key][a, b]
                                    for a in sources for b in sources
                                    if a != b and sources[a] is sources[b]}
            self.profiles.append(p)
        self.home = standing_positions(design)
        self.clock = clock or time.monotonic
        self.index = 0
        self.direction = None
        self.pending = None              # direction to hand over to, see tick()
        self.frame = 0
        self._next = 0.0
        self._sent = -math.inf           # when the last learned-gait frame went out
        self._easing = False

    @property
    def profile(self):
        return self.profiles[self.index]

    @property
    def active(self):
        """The gait playing now: the selected one, or REVERSE or TURN."""
        if self.direction is None:
            return self.profile
        return self.sources[self.profile.key][self.direction]

    @property
    def current_gait(self):
        return self.profile.key

    @property
    def walking(self):
        return self.direction is not None

    def switch_gait(self):
        """Next gait; only while stopped, so no frame ever jumps between gaits."""
        if self.walking:
            return False
        self.index = (self.index + 1) % len(self.profiles)
        self.frame = 0
        return True

    def start_movement(self, direction):
        own = self.trajectories[self.profile.key]
        if direction not in own:
            direction = direction.split('_')[0]          # 'fl_0.75' (Q, joystick) curves as 'fl'
            direction = direction if direction in own else FALLBACK.get(direction, direction)
        if direction not in own:
            return False
        if self.direction is None:
            # From standing: ease to the first frame instead of jumping to it.
            self._easing = True
            self._next = self.clock()
            self.direction = direction
        else:
            # Walking: keep the phase and hand over where the two meet.
            self.pending = direction if direction != self.direction else None
        return True

    def tick(self):
        """(positions, move_ms) when a frame is due, else None."""
        if self.direction is None:
            return None
        now = self.clock()
        if now < self._next:
            return None
        key = self.profile.key
        source = self.active
        if self._easing:
            self._easing = False
            self._next = now + source.ease_ms / 1000.0
            if isinstance(source, TableProfile):
                return (source.ramp or source.frames)[0], source.ease_ms
            return self.trajectories[key][self.direction][self.frame], source.ease_ms
        if self.pending and (self.direction, self.pending) not in self.switches[key]:
            # Another gait plays the new direction: ease to standing, then
            # into the new direction as from a stop.
            self.direction, self.pending = self.pending, None
            self.frame = 0
            self._easing = True
            self._next = now + source.ease_ms / 1000.0
            return list(self.home), source.ease_ms
        frames = self.trajectories[key][self.direction]
        if isinstance(source, TableProfile):
            # Paced by the clock from the end of the ease, where the ramp
            # starts; sent with move time 0, as the policy was trained. For a
            # table, frame counts frames since the ease, ramp first.
            count = int((now - self._next) * 1000.0 / source.frame_ms)
            if count == self.frame or now - self._sent < TABLE_SEND_MS / 1000.0:
                return None
            self.frame, self._sent = count, now
            if count < len(source.ramp):
                return source.ramp[count], 0
            return frames[count % len(frames)], 0
        if self.pending and self.frame in self.switches[key][self.direction, self.pending]:
            self.direction, self.pending = self.pending, None
            frames = self.trajectories[key][self.direction]
        self.frame = (self.frame + 1) % len(frames)
        self._next = now + source.frame_ms / 1000.0
        return frames[self.frame], source.frame_ms

    def motion(self):
        """(forward m/s, turn rad/s, left positive) the body moves at while a
        learned or turning gait plays, as it did on the full MuJoCo model,
        grown through the gait's ramp as its swing is; None while easing,
        standing or trotting. For the 3D view: those gaits are springy, on one
        foot or none for part of a cycle, so the joint angles alone do not
        tell how the body goes; a trot's feet do (robot_view.Steps)."""
        source = self.active
        if self.direction is None or self._easing or not isinstance(source, TableProfile) \
                or self.clock() < self._next:
            return None
        s = min(1.0, self.frame / len(source.ramp)) if source.ramp else 1.0
        share = s * s * (3.0 - 2.0 * s)                 # as ramp_in grows the swing
        return share * source.speed / 1000.0, share * source.turn_rate

    def stop(self):
        """Back to the standing pose: (positions, move_ms)."""
        ease = self.active.ease_ms
        self.direction = None
        self.pending = None
        self.frame = 0
        self._sent = -math.inf
        return list(self.home), ease
