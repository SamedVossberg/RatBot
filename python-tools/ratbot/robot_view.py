"""Live MuJoCo picture of the biomimetic robot in its commanded pose.

The model is the one the simulation and the learned gaits were made with:
model/rat_robot.xml and its part meshes, built from the Fusion document
Q8bot_rev2_5_SQuRo_Leg (see model/README.md). Nothing is simulated here. Every
frame shows the eight leg angles last sent to the robot and the head angle:

- the two servo joints of each leg take the GUI's joint pair, measured from
  the CAD pose the model was exported in;
- the four linkage joints follow from the leg's two parallelograms (the
  humerus turns with the shoulder crank, the ulna with the elbow crank, the
  pushrods stay parallel to their frame links), so the loop pins close
  exactly; Rig checks that on loading and refuses a model where they do not;
- the body is set down so the lowest front foot and the lowest hind foot touch
  the floor, using the same foot model as the gaits (squro_solver).

A new command is reached over its move time with the servos' time-based
profile, so the picture moves the way the robot is told to. Telemetry, when
there is some, puts the measured angles on the model instead.

In 3D control the robot commands the legs itself, and follow_walk shows them
from its replies instead. The body then leans as the robot's IMU reads,
turns with its heading and walks off across the floor, leaving its path
behind it (imu_walk.Track); the camera and the floor go along.

Rendering takes 5 to 15 ms a frame, so it runs on its own thread at 30 frames
a second, and the control loop only picks up finished frames. The model is
loaded once, on the GUI thread, when the view first shows (see
_context_on_gui_thread for where the GL context is made).
Without MuJoCo, or if the model or the GL context fails, ``RobotView.create``
returns None (or the view reports ``error``) and the GUI keeps its schematic
picture.
"""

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
    """Angles moving from where they are to a target over a move time."""

    def __init__(self, angles):
        self.start = list(angles)
        self.target = list(angles)
        self.t0 = 0.0
        self.duration = 0.0

    def at(self, now):
        if self.duration <= 0.0:
            return list(self.target)
        s = profile_fraction((now - self.t0) / self.duration)
        return [a + (b - a) * s for a, b in zip(self.start, self.target)]

    def go(self, target, move_ms, now):
        self.start = self.at(now)
        self.target = list(target)
        self.t0 = now
        self.duration = max(0.0, move_ms / 1000.0)


class Rig:
    """Where the GUI's joint angles go in the model, and where the body sits.

    ``qpos(angles, head_deg)`` returns the model's joint positions for eight
    leg angles in the GUI's terms (degrees, wire order, as move_all takes them)
    and a head angle. The servo signs and the CAD-pose angles are read from
    the model itself, so a re-exported model maps the same way.
    """

    def __init__(self, model, design):
        import mujoco
        self.mujoco = mujoco
        self.model = model
        self.solvers = design.leg_solvers()
        data = mujoco.MjData(model)
        mujoco.mj_kinematics(model, data)
        base = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'base')
        rotation = data.xmat[base].reshape(3, 3)

        def joint(name):
            index = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if index < 0:
                raise ValueError(f'the model has no joint {name}')
            axis = rotation.T @ data.xaxis[index]
            anchor = rotation.T @ (data.xanchor[index] - data.xpos[base])
            return int(model.jnt_qposadr[index]), axis, anchor

        self.legs = []
        for leg, prefix in enumerate(LEGS):
            # The model's servo A turns the elbow crank (the solver's q1, about
            # its B axis); servo B turns the shoulder crank (q2, axis A).
            elbow_adr, elbow_axis, elbow_point = joint(f'{prefix}_SERVO_elbow_A')
            shoulder_adr, shoulder_axis, shoulder_point = joint(f'{prefix}_SERVO_shoulder_B')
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

            # Across the body the feet sit where their contact geoms are, on
            # the body the ulna joint turns, outside the servo axes.
            foot = model.jnt_bodyid[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f'{prefix}_BRG_F_ulna')]
            contacts = [g for g in range(model.ngeom) if model.geom_bodyid[g] == foot and model.geom_contype[g]]
            foot_y = (float(np.mean([(rotation.T @ (data.geom_xpos[g] - data.xpos[base]))[1] for g in contacts]))
                      if contacts else shoulder_point[1])
            elbow_crank_pin, elbow = passive[3][2], passive[2][2]
            cad = (_near(leg_angle(elbow_crank_pin), self.solvers[leg].mount_pose[0]),
                   _near(leg_angle(elbow), self.solvers[leg].mount_pose[1]))
            self.legs.append({'a': elbow_adr, 'b': shoulder_adr, 'passive': [p[0] for p in passive],
                              'sign': sign, 'cad': cad, 'shoulder_x': shoulder_point[0] * 1000.0,
                              'foot_y': foot_y * 1000.0})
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

    def body_pose(self, angles):
        """(height m, pitch rad): lowest front and hind feet on the floor."""
        contacts = []
        for leg, solver in enumerate(self.solvers):
            q1, q2 = angles[leg * 2: leg * 2 + 2]
            foot = solver.pivots(q1, q2)['F']
            contacts.append((self.legs[leg]['shoulder_x'] + foot[0], solver.contact_depth(q1, q2)))
        front = max(contacts[:2], key=lambda c: c[1])
        hind = max(contacts[2:], key=lambda c: c[1])
        # Pitch about the body's y axis turns the nose down for a positive angle.
        pitch = math.atan2(hind[1] - front[1], front[0] - hind[0])
        pitch = max(-PITCH_LIMIT, min(PITCH_LIMIT, pitch))
        # A body point (x, depth) ends up x*sin + depth*cos below the base.
        height = max(x * math.sin(pitch) + d * math.cos(pitch) for x, d in (front, hind))
        return height / 1000.0, pitch

    def leaning_height(self, angles, roll, pitch):
        """Height (m) that sets the lowest foot on the floor, the body leaning
        by roll and pitch."""
        height = 0.0
        for leg, solver in enumerate(self.solvers):
            q1, q2 = angles[leg * 2: leg * 2 + 2]
            x = self.legs[leg]['shoulder_x'] + solver.pivots(q1, q2)['F'][0]
            y, depth = self.legs[leg]['foot_y'], solver.contact_depth(q1, q2)
            # How far the foot's contact point ends up below the base.
            below = (x * math.sin(pitch) - y * math.cos(pitch) * math.sin(roll)
                     + depth * math.cos(pitch) * math.cos(roll))
            height = max(height, below)
        return height / 1000.0

    def qpos(self, angles, head_deg=0.0, gravity=None, place=(0.0, 0.0, 0.0)):
        """Joint positions for the leg and head angles. The body rests on its
        lowest front and hind feet; with ``gravity`` (body axes, from the IMU)
        it leans that way instead, on its lowest foot. ``place`` is where it
        stands: x, y (m) and its heading (rad, left positive)."""
        qpos = self.model.qpos0.copy()
        self.leg_qpos(qpos, angles)
        if gravity is None:
            height, pitch = self.body_pose(angles)
            roll = 0.0
        else:
            roll, pitch = lean_angles(gravity)
            height = self.leaning_height(angles, roll, pitch)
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


def model_spec():
    """model/rat_robot.xml as an MjSpec, its meshes found next to it."""
    import mujoco
    spec = mujoco.MjSpec.from_file(MODEL_FILE)
    spec.meshdir = MODEL_DIR
    if hasattr(spec, 'compiler'):
        spec.compiler.meshdir = MODEL_DIR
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
        """Track an ImuWalk (3D control), every frame: the legs as the robot
        reports driving them, its lean while it does, and where it has walked
        to. Out of 3D control the legs follow the GUI's commands again and the
        body rests on its feet, where the robot last got to."""
        track = walk.track
        with self._lock:
            legs_id, trail_id = self._walk_ids
            # Not the goals of the reply that ends a session: the GUI's own
            # command to stand follows it.
            if walk.engaged and walk.legs is not None and walk.legs_id != legs_id:
                self._legs.go(walk.legs, STATUS_S * 1000.0, self.clock())
            if track.version != trail_id:
                self._trail = list(track.trail)
            self._walk_ids = (walk.legs_id, track.version)
            self._gravity = walk.lean
            self._place = (track.x, track.y, track.heading)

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
