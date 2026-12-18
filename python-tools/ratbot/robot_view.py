"""Live MuJoCo picture of the biomimetic robot in its commanded pose.

The model is the one the simulation and the reinforcement learning use:
model/rat_robot.xml and its part meshes, built from the Fusion document
Q8bot_rev2_5_SQuRo_Leg_silicone (silicone socks and tail, BNO085 IMU; see
model/README.md). Nothing is simulated here. Every frame shows the eight leg
angles last sent to the robot and the head angle:

- the two servo joints of each leg take the GUI's joint pair, measured from
  the CAD pose the model was exported in;
- the four linkage joints follow from the leg's two parallelograms (the
  humerus turns with the shoulder crank, the ulna with the elbow crank, the
  pushrods stay parallel to their frame links), so the loop pins close
  exactly; Rig checks that on loading and refuses a model where they do not;
- the body is set down so the lowest front foot and the lowest hind foot touch
  the floor, on the feet's own contact geometry in the model (the socks), so
  no foot sinks into the floor or floats above it (Rig.footing);
- the feet on the floor do not slip: as the legs push them back the body
  walks forward, and turns as they push unevenly (Steps).

A new command is reached over its move time with the servos' time-based
profile, so the picture moves the way the robot is told to. Telemetry, when
there is some, puts the measured angles on the model instead.

The robot walks off across the floor, leaving its path behind it
(imu_walk.Track); the camera and the floor go along. Out of 3D control its
steps move it. In 3D control the robot commands the legs itself, and
follow_walk shows them from its replies instead: the body then leans as the
robot's IMU reads and goes where Track puts it, turning with the IMU's
heading.

Rendering takes 5 to 15 ms a frame, so it runs on its own thread at 30 frames
a second, and the control loop only picks up finished frames. The model is
loaded once, on the GUI thread, when the view first shows (see
_context_on_gui_thread for where the GL context is made).
Without MuJoCo, or if the model or the GL context fails, ``RobotView.create``
returns None (or the view reports ``error``) and the GUI keeps its schematic
picture.
"""

import collections
import math
import os
import sys
import threading
import time

import numpy as np

MODEL_DIR = os.path.join(getattr(sys, '_MEIPASS', os.path.dirname(os.path.abspath(__file__))), 'model')
MODEL_FILE = os.path.join(MODEL_DIR, 'rat_robot.xml')

# Model leg prefixes in wire order FL, FR, BL, BR.
LEGS = ('FL', 'FR', 'HL', 'HR')
# Linkage joints, as children of the elbow crank (servo A) of each leg.
PASSIVE = ('BRG_A_humerus', 'BRG_D_hiprod', 'BRG_F_ulna', 'BRG_C_kneerod')
HEAD_JOINT = 'NECK_servo_yaw'
FPS = 30
PITCH_LIMIT = math.radians(20)       # body tilt shown at most
# Default camera: front right, a little above, the nose towards the right.
CAMERA = {'azimuth': 128.0, 'elevation': -16.0, 'distance': 0.31}
LOOP_TOLERANCE = 1e-5                # m, loop pin residual Rig accepts
# The floor moves with the robot in whole periods of its grid (two 25 mm
# squares), so the lines stay where they are.
FLOOR_PERIOD = 0.05
TRAIL_WIDTH = 3                      # pixels, the path drawn behind the robot (a line: cheap at any length)
TRAIL_LIFT = 0.0005                  # m above the floor
STATUS_S = 0.02                      # 3D control's replies, one per policy step
# Steps: poses compared every STEP_S (the learned gaits' frame time). A foot
# bears weight below CONTACT_BAND above the floor, fully at the floor. A
# planted foot moving further than JUMP between two poses was snapped to (a
# measured pose), not stepped: that move does not walk the body.
STEP_S = 0.005
CONTACT_BAND = 0.002                 # m
JUMP = 0.01                          # m
HISTORY_S = 0.5                      # leg moves Motion keeps, for the steps to catch up on
# Geom types the feet's contact geometry may have (mjtGeom).
SPHERE, CAPSULE, CYLINDER, BOX = 2, 3, 5, 6


def available():
    """True when MuJoCo imports and the model files are there."""
    try:
        import mujoco  # noqa: F401
    except ImportError:
        return False
    return os.path.isfile(MODEL_FILE)


def _rgba(colour, alpha=1.0):
    colour = colour.lstrip('#')
    return [int(colour[i:i + 2], 16) / 255.0 for i in (0, 2, 4)] + [alpha]


def profile_fraction(t):
    """The servos' time-based profile: share of a move done at time share t.

    The firmware sets the acceleration time to a third of the move time
    (q8Dynamixel::setProfile), so speed ramps up over the first third, holds,
    and ramps down over the last third.
    """
    t = min(1.0, max(0.0, t))
    ramp = 1.0 / 3.0
    peak = 1.0 / (1.0 - ramp)
    if t < ramp:
        return 0.5 * peak / ramp * t * t
    if t < 1.0 - ramp:
        return 0.5 * peak * ramp + peak * (t - ramp)
    return 1.0 - 0.5 * peak / ramp * (1.0 - t) ** 2


class Motion:
    """Angles moving from where they are to a target over a move time. The
    moves begun in the last HISTORY_S are kept, so ``at`` can look back."""

    def __init__(self, angles):
        self.start = list(angles)
        self.target = list(angles)
        self.t0 = 0.0
        self.duration = 0.0
        self._past = collections.deque()     # earlier moves (start, target, t0, duration), oldest first

    def at(self, now):
        start, target, t0, duration = self.start, self.target, self.t0, self.duration
        if now < t0:
            for start, target, t0, duration in reversed(self._past):
                if now >= t0:
                    break
        if duration <= 0.0:
            return list(target)
        s = profile_fraction((now - t0) / duration)
        return [a + (b - a) * s for a, b in zip(start, target)]

    def go(self, target, move_ms, now):
        start = self.at(now)
        self._past.append((self.start, self.target, self.t0, self.duration))
        while len(self._past) > 1 and self._past[1][2] <= now - HISTORY_S:
            self._past.popleft()
        self.start = start
        self.target = list(target)
        self.t0 = now
        self.duration = max(0.0, move_ms / 1000.0)


class Rig:
    """Where the GUI's joint angles go in the model, and where the body sits.

    ``qpos(angles, head_deg)`` returns the model's joint positions for eight
    leg angles in the GUI's terms (degrees, wire order, as move_all takes them)
    and a head angle. The servo signs, the CAD-pose angles and the feet the
    body rests on are read from the model itself, so a re-exported model maps
    the same way.
    """

    def __init__(self, model, design):
        import mujoco
        self.mujoco = mujoco
        self.model = model
        self.solvers = design.leg_solvers()
        data = mujoco.MjData(model)
        mujoco.mj_kinematics(model, data)
        base = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'base')
        self._body = base
        self._data = mujoco.MjData(model)         # for footing: only the legs posed
        rotation = data.xmat[base].reshape(3, 3)

        def joint(name):
            index = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if index < 0:
                raise ValueError(f'the model has no joint {name}')
            axis = rotation.T @ data.xaxis[index]
            anchor = rotation.T @ (data.xanchor[index] - data.xpos[base])
            return int(model.jnt_qposadr[index]), axis, anchor

        self.legs = []
        self.feet = []                  # the body each foot is on: the one the ulna joint turns
        geoms = []
        for leg, prefix in enumerate(LEGS):
            # The model's servo A turns the elbow crank (the solver's q1, about
            # its B axis); servo B turns the shoulder crank (q2, axis A).
            elbow_adr, elbow_axis, elbow_point = joint(f'{prefix}_SERVO_elbow_A')
            shoulder_adr, shoulder_axis, _ = joint(f'{prefix}_SERVO_shoulder_B')
            passive = [joint(f'{prefix}_{name}') for name in PASSIVE]
            # A positive GUI angle turns the leg from the nose towards the
            # floor, which is a turn about the body's +y (left) axis.
            sign = 1.0 if elbow_axis[1] > 0 else -1.0
            for axis in [elbow_axis, shoulder_axis] + [p[1] for p in passive]:
                if axis @ np.array([0.0, sign, 0.0]) < 0.999:
                    raise ValueError(f'{prefix}: the leg joints are not parallel')

            def leg_angle(point):
                # Direction from the elbow-crank axis in the leg frame (x
                # towards the nose, y down), as the solver measures q1 and q2.
                return math.degrees(math.atan2(-(point[2] - elbow_point[2]), point[0] - elbow_point[0]))

            # The foot touches the floor with its contact geoms: the sock's
            # tip and outline, the shank and the bosses.
            foot = int(model.jnt_bodyid[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f'{prefix}_BRG_F_ulna')])
            contacts = [g for g in range(model.ngeom) if model.geom_bodyid[g] == foot and model.geom_contype[g]]
            if not contacts:
                raise ValueError(f'{prefix}: the foot has no contact geometry')
            if any(model.geom_type[g] not in (SPHERE, CAPSULE, CYLINDER, BOX) for g in contacts):
                raise ValueError(f'{prefix}: the foot has contact geometry other than spheres, capsules, '
                                 'cylinders and boxes')
            self.feet.append(foot)
            geoms.append(contacts)
            elbow_crank_pin, elbow = passive[3][2], passive[2][2]
            cad = (_near(leg_angle(elbow_crank_pin), self.solvers[leg].mount_pose[0]),
                   _near(leg_angle(elbow), self.solvers[leg].mount_pose[1]))
            self.legs.append({'a': elbow_adr, 'b': shoulder_adr, 'passive': [p[0] for p in passive],
                              'sign': sign, 'cad': cad})
        self._geoms = np.array([g for contacts in geoms for g in contacts])
        ends = np.cumsum([len(contacts) for contacts in geoms])
        self._slices = [slice(a, b) for a, b in zip(np.r_[0, ends[:-1]], ends)]
        self._kind = model.geom_type[self._geoms]
        self._size = model.geom_size[self._geoms]
        head_adr, head_axis, _ = joint(HEAD_JOINT)
        self.head = (head_adr, 1.0 if head_axis[2] > 0 else -1.0)
        free = next(j for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE)
        self.base = int(model.jnt_qposadr[free])
        self._check_loops(data)

    def leg_qpos(self, qpos, angles):
        for leg, rig in enumerate(self.legs):
            q1, q2 = angles[leg * 2: leg * 2 + 2]
            a = rig['sign'] * math.radians(q1 - rig['cad'][0])   # elbow crank
            b = rig['sign'] * math.radians(q2 - rig['cad'][1])   # shoulder crank = humerus
            humerus, hiprod, ulna, kneerod = rig['passive']
            qpos[rig['a']], qpos[rig['b']] = a, b
            qpos[humerus] = b - a      # humerus, carried by the elbow crank
            qpos[hiprod] = -b          # hip pushrod stays level with the frame
            qpos[ulna] = a - b         # ulna turns with the elbow crank
            qpos[kneerod] = b - a      # knee pushrod stays parallel to the humerus

    def footing(self, angles, gravity=None):
        """How the body rests on the floor on these leg angles: (height m,
        pitch, roll rad, feet). It rests on its lowest front and hind feet,
        level across; with ``gravity`` (body axes, from the IMU) it leans that
        way instead, on its lowest foot. ``feet`` holds, for each foot, its
        lowest point (base axes, m), how high that is above the floor (m) and
        the foot's frame in base axes (origin, rotation)."""
        shapes, frames = self._shapes(angles)
        if gravity is None:
            # The lowest front and hind points level; they move round the feet
            # as the body pitches, so settle the pitch by repeating.
            roll, pitch = 0.0, 0.0
            for _ in range(4):
                depths, points = _lowest(shapes, self._slices, _tilt(pitch, roll))
                front = points[max((0, 1), key=lambda k: depths[k])]
                hind = points[max((2, 3), key=lambda k: depths[k])]
                # Pitch about the body's y axis turns the nose down for a positive angle.
                level = max(-PITCH_LIMIT, min(PITCH_LIMIT, math.atan2(front[2] - hind[2], front[0] - hind[0])))
                settled = abs(level - pitch) < 1e-6
                pitch = level
                if settled:
                    break
        else:
            roll, pitch = lean_angles(gravity)
        depths, points = _lowest(shapes, self._slices, _tilt(pitch, roll))
        height = max(depths)
        feet = [(point, height - depth, frame) for point, depth, frame in zip(points, depths, frames)]
        return height, pitch, roll, feet

    def _shapes(self, angles):
        """The feet's contact geoms in base axes on these leg angles: (centres,
        rotations), and each foot's frame (origin, rotation)."""
        data = self._data
        data.qpos[:] = self.model.qpos0
        self.leg_qpos(data.qpos, angles)
        self.mujoco.mj_kinematics(self.model, data)
        origin, rotation = data.xpos[self._body], data.xmat[self._body].reshape(3, 3)
        centres = (data.geom_xpos[self._geoms] - origin) @ rotation
        rotations = rotation.T @ data.geom_xmat[self._geoms].reshape(-1, 3, 3)
        frames = [((data.xpos[b] - origin) @ rotation, rotation.T @ data.xmat[b].reshape(3, 3)) for b in self.feet]
        return (self._kind, self._size, centres, rotations), frames

    def qpos(self, angles, head_deg=0.0, gravity=None, place=(0.0, 0.0, 0.0)):
        """Joint positions for the leg and head angles, the body resting on
        its feet (footing). ``place`` is where it stands: x, y (m) and its
        heading (rad, left positive)."""
        qpos = self.model.qpos0.copy()
        self.leg_qpos(qpos, angles)
        height, pitch, roll, _ = self.footing(angles, gravity)
        x, y, heading = place
        qpos[self.base: self.base + 3] = (x, y, height)
        qpos[self.base + 3: self.base + 7] = body_quat(heading, pitch, roll)
        adr, sign = self.head
        qpos[adr] = sign * math.radians(head_deg)
        return qpos

    def loop_residual(self, data):
        """Largest gap between the two halves of any loop pin, in m."""
        worst = 0.0
        for e in range(self.model.neq):
            b1, b2 = self.model.eq_obj1id[e], self.model.eq_obj2id[e]
            p1 = data.xpos[b1] + data.xmat[b1].reshape(3, 3) @ self.model.eq_data[e][:3]
            p2 = data.xpos[b2] + data.xmat[b2].reshape(3, 3) @ self.model.eq_data[e][3:6]
            worst = max(worst, float(np.linalg.norm(p1 - p2)))
        return worst

    def _check_loops(self, data):
        angles = []
        for rig in self.legs:
            angles += [rig['cad'][0] + 15.0, rig['cad'][1] - 10.0]
        data.qpos[:] = self.qpos(angles)
        self.mujoco.mj_kinematics(self.model, data)
        residual = self.loop_residual(data)
        if residual > LOOP_TOLERANCE:
            raise ValueError(f'the leg linkages do not close ({residual * 1000:.3f} mm)')


def _tilt(pitch, roll):
    """The base's axes in a level frame that turns with its heading: pitched
    about y, then rolled about x, as body_quat turns it."""
    cp, sp, cr, sr = math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    return np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]]) @ np.array(
        [[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])


def _lowest(shapes, feet, tilt):
    """Each foot's lowest point, the base tilted so: (how far below the base
    they are, m; the points in base axes). ``feet`` slices the geoms by foot."""
    kind, size, centres, rotations = shapes
    down = -tilt[2]
    radius, half = size[:, 0], size[:, 1]
    axis = rotations[:, :, 2]
    along = axis @ down
    points = centres.copy()
    # Capsules and cylinders lie along their z: the end nearer the floor.
    long = (kind == CAPSULE) | (kind == CYLINDER)
    points[long] += (half * np.sign(along))[long, None] * axis[long]
    # Spheres and capsules reach a radius further, straight down.
    rounded = (kind == SPHERE) | (kind == CAPSULE)
    points[rounded] += radius[rounded, None] * down
    # A cylinder's rim: a radius out from its end, towards the floor.
    rim = kind == CYLINDER
    side = down - along[:, None] * axis
    points[rim] += (radius / np.maximum(np.linalg.norm(side, axis=1), 1e-12))[rim, None] * side[rim]
    # A box's corner nearest the floor.
    box = kind == BOX
    if box.any():
        signs = np.sign(np.einsum('nij,i->nj', rotations[box], down))
        points[box] += np.einsum('nij,nj->ni', rotations[box], signs * size[box])
    below = points @ down
    lowest = [part.start + int(np.argmax(below[part])) for part in feet]
    return [float(below[k]) for k in lowest], [points[k] for k in lowest]


class Steps:
    """How the feet on the floor carry the body over it.

    A foot on the floor does not slip: the point of it that touches the floor
    is followed from one pose of the legs to the next, and as the leg pushes
    it back the body goes forward. The body's move in the plane is the one
    that keeps the feet on the floor where they are as closely as a rigid
    body can, each foot counting as firmly as it is down (a foot CONTACT_BAND
    above the floor not at all). The legs only swing fore and aft, so the
    stance feet slide sideways in a turn: the turn shown is the one with the
    least sliding.
    """

    def __init__(self, rig):
        self.rig = rig
        self._feet = None       # per foot: its contact point in its own frame, that point level with the base, weight
        self._angles = None

    def reset(self):
        """Forget the last pose: the next is a new start."""
        self._feet = None

    def step(self, angles):
        """The body's move from the last pose to the one on these leg angles:
        (forward m, left m, turn rad, left positive) in its heading at the last
        pose. None for the first pose after a reset."""
        angles = list(angles)
        if self._feet is not None and angles == self._angles:
            return 0.0, 0.0, 0.0                     # standing still
        self._angles = angles
        _, pitch, roll, feet = self.rig.footing(angles)
        tilt = _tilt(pitch, roll)
        now, before, after, weights = [], [], [], []
        for k, (point, height, (origin, rotation)) in enumerate(feet):
            weight = max(0.0, 1.0 - height / CONTACT_BAND)
            if self._feet is not None:
                local, level, last = self._feet[k]
                before.append(level)
                after.append((tilt @ (origin + rotation @ local))[:2])
                weights.append(min(weight, last))
            now.append((rotation.T @ (point - origin), (tilt @ point)[:2], weight))
        first, self._feet = self._feet is None, now
        if first:
            return None
        return rigid_move(np.array(before), np.array(after), np.array(weights))


def rigid_move(before, after, weights):
    """The body's move (forward, left, turn) that holds the floor points it
    stands on still, weighted, as closely as can be: ``before`` and ``after``
    are where they were relative to the body (heading-level axes, m) before
    and after the move. With nothing to stand on it stays put, on a single
    point it does not turn, and a point that jumps (JUMP) stops the move."""
    total = weights.sum()
    if total < 1e-6 or np.max(np.linalg.norm(after - before, axis=1)[weights > 0]) > JUMP:
        return 0.0, 0.0, 0.0
    centre_before, centre_after = weights @ before / total, weights @ after / total
    a, b = after - centre_after, before - centre_before
    spread = weights @ (a * a).sum(axis=1)
    turn = (math.atan2(weights @ (a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]), weights @ (a * b).sum(axis=1))
            if spread > 1e-10 else 0.0)
    c, s = math.cos(turn), math.sin(turn)
    forward, left = centre_before - np.array([[c, -s], [s, c]]) @ centre_after
    return float(forward), float(left), turn


def walked(place, move):
    """``place`` (x, y, heading) after the body's ``move`` (forward, left,
    turn) from it. With a move for ``place``: the two moves as one."""
    x, y, heading = place
    forward, left, turn = move
    c, s = math.cos(heading), math.sin(heading)
    return x + c * forward - s * left, y + s * forward + c * left, heading + turn


def _context_on_gui_thread():
    """Where the view's GL context must be made.

    GLFW, MuJoCo's default off macOS, makes contexts only on the main thread;
    any thread may then render with one. CGL, the default on macOS, locks a
    context to the thread that first makes it current, so there the render
    thread makes its own.
    """
    backend = os.environ.get('MUJOCO_GL', '').lower()
    return (backend or ('cgl' if sys.platform == 'darwin' else 'glfw')) == 'glfw'


def lean_angles(gravity):
    """(roll, pitch) in rad from gravity in body axes (x forward, y left, z
    up): roll lowers the right side, pitch the nose, as body tilt counts them."""
    gx, gy, gz = gravity
    norm = math.sqrt(gx * gx + gy * gy + gz * gz) or 1.0
    return math.atan2(-gy, -gz), math.asin(max(-1.0, min(1.0, gx / norm)))


def body_quat(heading, pitch, roll=0.0):
    """The base's orientation: turned by heading about the vertical, by pitch
    about its y axis, by roll about its x axis (in that order)."""
    def mul(a, b):
        return (a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
                a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
                a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
                a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0])
    yaw = (math.cos(heading / 2), 0.0, 0.0, math.sin(heading / 2))
    tilt = (math.cos(pitch / 2), 0.0, math.sin(pitch / 2), 0.0)
    return mul(mul(yaw, tilt), (math.cos(roll / 2), math.sin(roll / 2), 0.0, 0.0))


def _near(angle, reference):
    return angle + 360.0 * round((reference - angle) / 360.0)


def model_spec(path=None):
    """model/rat_robot.xml (or the model file at ``path``) as an MjSpec, its
    meshes found next to it."""
    import mujoco
    path = path or MODEL_FILE
    spec = mujoco.MjSpec.from_file(path)
    spec.meshdir = os.path.dirname(path)
    if hasattr(spec, 'compiler'):
        spec.compiler.meshdir = os.path.dirname(path)
    return spec


def load_model(size):
    """The robot model with a floor, lights and an offscreen buffer for ``size``."""
    import mujoco
    import eth_theme as eth
    spec = model_spec()
    width, height = size
    spec.visual.global_.offwidth = max(width, 640)
    spec.visual.global_.offheight = max(height, 480)
    spec.visual.headlight.diffuse = [0.55, 0.55, 0.55]
    spec.visual.headlight.ambient = [0.32, 0.32, 0.32]
    spec.visual.headlight.specular = [0.0, 0.0, 0.0]
    spec.visual.quality.shadowsize = 2048
    # The floor fades into the card behind the picture.
    spec.visual.rgba.fog = _rgba(eth.PANEL)
    spec.visual.map.fogstart = 1.2
    spec.visual.map.fogend = 3.0
    spec.add_texture(name='backdrop', type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT,
                     rgb1=_rgba(eth.PANEL)[:3], rgb2=_rgba(eth.PANEL)[:3], width=16, height=96)
    spec.add_texture(name='grid', type=mujoco.mjtTexture.mjTEXTURE_2D,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER, mark=mujoco.mjtMark.mjMARK_EDGE,
                     rgb1=_rgba(eth.MODEL_FLOOR)[:3], rgb2=_rgba(eth.MODEL_FLOOR)[:3],
                     markrgb=_rgba(eth.MODEL_FLOOR_LINE)[:3], width=512, height=512)
    material = spec.add_material(name='floor', reflectance=0.0)
    material.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = 'grid'
    # A checker texture holds 2 x 2 squares: 20 repeats a metre gives the
    # schematic's 25 mm grid.
    material.texrepeat = [20.0, 20.0]
    material.texuniform = True
    spec.worldbody.add_geom(name='floor', type=mujoco.mjtGeom.mjGEOM_PLANE, size=[1.0, 1.0, 0.01],
                            material='floor', contype=0, conaffinity=0, group=0)
    spec.worldbody.add_light(name='key', pos=[0.25, -0.35, 0.8], dir=[-0.3, 0.45, -1.0],
                             diffuse=[0.55, 0.55, 0.55], specular=[0.1, 0.1, 0.1], castshadow=True)
    return spec.compile()


class RobotView:
    """The rendered robot, kept current from the commands sent to it."""

    def __init__(self, design, size=(800, 480), clock=time.monotonic, fps=FPS):
        self.design = design
        self.size = tuple(size)
        self.clock = clock
        self.period = 1.0 / fps
        self.error = None
        self.ready = False
        self._lock = threading.Lock()
        self._legs = Motion(self.rest_pose(design))
        self._head = Motion([0.0])
        self._head_sign = 1.0
        self._gravity = None                 # 3D control: the lean the IMU reads
        self._place = (0.0, 0.0, 0.0)        # x, y, heading
        self._trail = []
        self._walk_ids = (None, None)        # the ImuWalk legs and Track path last taken
        self._driven = False                 # in 3D control: Track moves the body, not its steps
        self._recorded = None                # a gait's motion on the full model (follow_trot), instead of its steps
        self._stepped_to = None              # the time the steps have been followed up to
        self._walked = (0.0, 0.0, 0.0)       # the steps' move since follow_walk last took it
        self.camera = dict(CAMERA)
        self._pixels = None
        self._frame_id = 0
        self._shown_id = -1
        self._surface = None
        self._stop = threading.Event()
        self._renderer = None
        try:
            import mujoco
            self._model = load_model(self.size)
            self._rig = Rig(self._model, design)
            self._steps = Steps(self._rig)
            if _context_on_gui_thread():
                self._renderer = mujoco.Renderer(self._model, self.size[1], self.size[0])
        except Exception as error:      # no GL, no model: the GUI keeps its schematic
            self.error = f'{type(error).__name__}: {error}'
            self._thread = None
            return
        self._thread = threading.Thread(target=self._run, name='robot-view', daemon=True)
        self._thread.start()

    @classmethod
    def create(cls, design, **kwargs):
        """A view for a design with a model, or None when it cannot be shown."""
        if not design.per_leg or not available():
            return None
        return cls(design, **kwargs)

    @staticmethod
    def rest_pose(design):
        """Before anything is sent: crouched, feet under the hips."""
        from stand_up import CROUCH_DEPTH
        positions = []
        for solver in design.leg_solvers():
            q1, q2, ok = solver.ik_solve(solver.spec.stance[0], CROUCH_DEPTH - solver.contact_radius)
            positions += [float(q1), float(q2)] if ok else list(solver.mount_pose)
        return positions

    # --- commands, from the GUI thread -----------------------------------
    def legs(self, angles, move_ms=0):
        """Eight leg angles sent with this move time; a q8_espnow listener."""
        with self._lock:
            self._legs.go([float(a) for a in angles], move_ms, self.clock())

    def measured(self, angles):
        """Angles read back from the servos: shown at once."""
        self.legs(angles, 0)

    def head(self, deg, move_ms=0):
        with self._lock:
            self._head.go([float(deg)], move_ms, self.clock())

    def follow_head(self, head):
        """Track a HeadControl: its angle, and its left/right swap.

        A positive servo angle turns the head left unless the sense is
        swapped. A new angle is reached over the head's own move time.
        """
        from head_control import MOVE_MS
        self._head_sign = -1.0 if head.reversed else 1.0
        with self._lock:
            if head.angle != self._head.target[0]:
                self._head.go([float(head.angle)], MOVE_MS, self.clock())

    def follow_walk(self, walk):
        """Track an ImuWalk, every frame. In 3D control: the legs as the robot
        reports driving them, its lean while it does, and where it has walked
        to. Out of it the legs follow the GUI's commands again, the body rests
        on its feet, and its steps walk the Track on from where the robot last
        got to, so both move the one robot over the one floor."""
        track = walk.track
        with self._lock:
            legs_id, trail_id = self._walk_ids
            # Not the goals of the reply that ends a session: the GUI's own
            # command to stand follows it.
            if walk.engaged and walk.legs is not None and walk.legs_id != legs_id:
                self._legs.go(walk.legs, STATUS_S * 1000.0, self.clock())
            self._driven = walk.engaged
            if not walk.engaged and any(self._walked):
                track.walk(*self._walked)
            self._walked = (0.0, 0.0, 0.0)
            if track.version != trail_id:
                self._trail = list(track.trail)
            self._walk_ids = (walk.legs_id, track.version)
            self._gravity = walk.lean
            self._place = (track.x, track.y, track.heading)

    def follow_trot(self, trot):
        """Track a SquroTrot, every frame: while it plays a learned or turning
        gait the body moves as that gait moved the full model (its motion()),
        not by its steps, which do not tell for those springy gaits."""
        motion = trot.motion() if trot is not None else None
        with self._lock:
            self._recorded = motion

    def orbit(self, dx, dy):
        self.camera['azimuth'] = (self.camera['azimuth'] - dx * 0.4) % 360.0
        self.camera['elevation'] = max(-80.0, min(-2.0, self.camera['elevation'] - dy * 0.3))

    def zoom(self, steps):
        self.camera['distance'] = max(0.15, min(1.2, self.camera['distance'] * 0.9 ** steps))

    def reset_camera(self):
        self.camera = dict(CAMERA)

    def pose(self):
        """(leg angles, head angle) as they are being shown now."""
        now = self.clock()
        with self._lock:
            return self._legs.at(now), self._head.at(now)[0] * self._head_sign

    def body(self):
        """(gravity or None, place, path) as they are being shown now."""
        with self._lock:
            return self._gravity, self._place, self._trail

    def follow_steps(self):
        """Walk the body on with the legs' steps since the last call (Steps),
        out of 3D control: the poses in between are taken every STEP_S, so
        no step is missed between two frames. While a gait's recorded motion
        is known (follow_trot), it moves at that instead."""
        now = self.clock()
        with self._lock:
            since, self._stepped_to = self._stepped_to, now
            driven, recorded = self._driven, self._recorded
            fresh = driven or since is None or not 0.0 < now - since <= HISTORY_S
            poses = []
            if not fresh and recorded is None:
                count = math.ceil((now - since) / STEP_S - 1e-9)
                poses = [self._legs.at(since + (now - since) * k / count) for k in range(count + 1)]
        if not poses:
            self._steps.reset()           # the steps start again from the next pose
        if driven:
            return
        move = (0.0, 0.0, 0.0)
        if recorded is not None and not fresh:
            # Along the arc at that speed and turn rate.
            speed, rate = recorded
            distance, turn = speed * (now - since), rate * (now - since)
            move = (distance * math.cos(turn / 2.0), distance * math.sin(turn / 2.0), turn)
        for angles in poses:
            step = self._steps.step(angles)
            if step is not None:
                move = walked(move, step)
        if any(move):
            with self._lock:
                if not self._driven:
                    self._walked = walked(self._walked, move)
                    self._place = walked(self._place, move)

    # --- frames ----------------------------------------------------------
    def surface(self):
        """The latest frame as a pygame Surface, or None until there is one."""
        import pygame
        with self._lock:
            pixels, frame_id = self._pixels, self._frame_id
        if pixels is not None and frame_id != self._shown_id:
            # Each frame is a fresh array, so it can be wrapped without a copy;
            # converting once here saves converting at every blit.
            frame = pygame.image.frombuffer(pixels, self.size, 'RGB')
            self._surface = frame.convert() if pygame.display.get_surface() else frame
            self._shown_id = frame_id
        return self._surface

    def next_frame(self, timeout=5.0):
        """Wait for a frame begun after this call: the Surface, or None if the
        view failed or none came in time. For pictures and tests."""
        with self._lock:
            wanted = self._frame_id + 2          # the frame in progress may predate the call
        deadline = time.monotonic() + timeout
        while self.error is None and time.monotonic() < deadline:
            with self._lock:
                arrived = self._frame_id >= wanted
            if arrived:
                return self.surface()
            time.sleep(0.01)
        return None

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def _run(self):
        import mujoco
        model, rig, renderer = self._model, self._rig, self._renderer
        if renderer is None:
            try:
                renderer = mujoco.Renderer(model, self.size[1], self.size[0])
            except Exception as error:
                self.error = f'{type(error).__name__}: {error}'
                return
        data = mujoco.MjData(model)
        camera = mujoco.MjvCamera()
        option = mujoco.MjvOption()
        floor = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, 'floor')
        try:
            renderer.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = 0
            renderer.scene.flags[mujoco.mjtRndFlag.mjRND_FOG] = 1
            self.ready = True
            while not self._stop.is_set():
                started = time.monotonic()
                self.follow_steps()
                angles, head = self.pose()
                gravity, place, trail = self.body()
                data.qpos[:] = rig.qpos(angles, head, gravity, place)
                mujoco.mj_kinematics(model, data)
                x, y = place[:2]
                # The floor goes along, in whole grid periods (a static geom: set where it is drawn).
                data.geom_xpos[floor][:2] = (round(x / FLOOR_PERIOD) * FLOOR_PERIOD,
                                             round(y / FLOOR_PERIOD) * FLOOR_PERIOD)
                camera.lookat[:] = (x, y, data.qpos[rig.base + 2] * 0.55)
                camera.azimuth = self.camera['azimuth']
                camera.elevation = self.camera['elevation']
                camera.distance = self.camera['distance']
                renderer.update_scene(data, camera=camera, scene_option=option)
                _draw_trail(renderer.scene, trail)
                pixels = renderer.render()
                with self._lock:
                    self._pixels = pixels
                    self._frame_id += 1
                self._stop.wait(max(0.0, self.period - (time.monotonic() - started)))
        except Exception as error:
            self.error = f'{type(error).__name__}: {error}'
        finally:
            self.ready = False
            renderer.close()


def _draw_trail(scene, trail):
    """The path the robot walked, as a line on the floor."""
    import mujoco
    import eth_theme as eth
    count = min(len(trail) - 1, scene.maxgeom - scene.ngeom)
    if count <= 0:
        return
    rgba = np.array(_rgba(eth.ACCENT, 0.9), dtype=np.float32)
    points = trail[-count - 1:]
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        geom = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_LINE, np.zeros(3), np.zeros(3), np.zeros(9), rgba)
        mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_LINE, TRAIL_WIDTH,
                             np.array([x0, y0, TRAIL_LIFT]), np.array([x1, y1, TRAIL_LIFT]))
        scene.ngeom += 1
