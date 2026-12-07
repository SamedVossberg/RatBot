"""Play the GUI's gaits on the full MuJoCo model and measure how the body moves.

The frames go to the model's servo actuators exactly as the GUI sends them to
the robot: the same joint angles (mapped as robot_view.Rig maps them), each
reached over its move time with the servos' time-based profile, from a
standing start. The model is model/rat_robot.xml with its validated solver
settings (1 ms steps, noslip) on a floor like the simulation's scene.

This is how REVERSE and TURN in squro_gait were chosen, and the learned gaits'
recorded full-model speeds come out within 4 % here. Run it to check a gait
change before trying it on the robot:

    python ratbot/gait_sim.py              # every gait, every direction
    python ratbot/gait_sim.py --seconds 8 --friction 0.4 --kp 2

``--kp`` scales the servo stiffness: the XL330's P gain divisor is uncertain
by a factor of two (robot/mujoco/README.md), so check both.
"""

import argparse
import math
import time

from robot_view import LEGS, Rig, model_spec, profile_fraction

SETTLE_S = 1.4          # standing still before walking


def load_model(friction=None, kp_scale=1.0):
    """rat_robot.xml on a floor, with foot friction and servo stiffness set."""
    import mujoco
    spec = model_spec()
    # As robot/mujoco/scene.xml: the floor touches legs and body (bits 2, 4).
    spec.worldbody.add_geom(name='floor', type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05],
                            contype=1, conaffinity=6, condim=3, friction=[0.5, 0.005, 0.0001])
    model = spec.compile()
    for g in range(model.ngeom):
        if friction is not None and model.geom_priority[g] == 1:     # the feet decide
            model.geom_friction[g, 0] = friction
    for a in range(model.nu):
        model.actuator_gainprm[a, 0] *= kp_scale
        model.actuator_biasprm[a, 1] *= kp_scale
    return model


class GaitSim:
    """The robot model driven by GUI commands: move_all(angles, ms), run_until(t)."""

    def __init__(self, design, friction=None, kp_scale=1.0):
        import mujoco
        self.mujoco = mujoco
        self.model = load_model(friction, kp_scale)
        self.data = mujoco.MjData(self.model)
        mujoco.mj_resetDataKeyframe(self.model, self.data, 0)    # the CAD stance
        mujoco.mj_forward(self.model, self.data)
        self.rig = Rig(self.model, design)
        actuator = {self.model.actuator_trnid[a, 0]: a for a in range(self.model.nu)}
        joint = lambda name: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
        self.actuators = []
        for prefix in LEGS:
            self.actuators += [actuator[joint(f'{prefix}_SERVO_elbow_A')],
                               actuator[joint(f'{prefix}_SERVO_shoulder_B')]]
        self.goal = [c for rig in self.rig.legs for c in rig['cad']]
        self._move = (self.goal, self.goal, 0.0, 0.0)
        self.base = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, 'base')

    def move_all(self, angles, move_ms):
        """As q8_espnow.move_all: a new goal, reached over move_ms from the current one."""
        self._move = (self._target(), [float(a) for a in angles], self.data.time, move_ms / 1000.0)
        return True

    def _target(self):
        start, goal, t0, duration = self._move
        if duration <= 0.0:
            return list(goal)
        s = profile_fraction((self.data.time - t0) / duration)
        return [a + (b - a) * s for a, b in zip(start, goal)]

    def run_until(self, t):
        while self.data.time < t - 1e-9:
            target = self._target()
            for leg, rig in enumerate(self.rig.legs):
                for k, actuator in enumerate(self.actuators[leg * 2: leg * 2 + 2]):
                    ctrl = rig['sign'] * math.radians(target[leg * 2 + k] - rig['cad'][k])
                    low, high = self.model.actuator_ctrlrange[actuator]
                    self.data.ctrl[actuator] = min(high, max(low, ctrl))
            self.mujoco.mj_step(self.model, self.data)

    def heading(self):
        """(x, y in mm, yaw in rad) of the body."""
        w, x, y, z = self.data.qpos[3:7]
        return (self.data.qpos[0] * 1000.0, self.data.qpos[1] * 1000.0,
                math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))

    def upright(self):
        return self.data.xmat[self.base].reshape(3, 3)[2, 2] > 0.5


def walk(trot, key, direction, seconds=5.0, friction=None, kp_scale=1.0):
    """Stand, then walk one gait one way as the GUI would; the body's average
    speed: {'vx', 'vy' mm/s along its own heading as it turns, 'wz' deg/s,
    'fell'}. On a curve vx is the speed along the path."""
    sim = GaitSim(trot.design, friction, kp_scale)
    sim.move_all(trot.home, 800)
    sim.run_until(SETTLE_S)
    trot.stop()
    trot.clock = lambda: sim.data.time
    trot.index = [p.key for p in trot.profiles].index(key)
    trot.start_movement(direction)
    sim.move_all(*trot.tick())               # the ease into the first frame
    sim.run_until(sim.data.time + trot.active.ease_ms / 1000.0)
    start = sim.heading()                    # measured from where the ease ends
    turned, last, end = 0.0, start[2], sim.data.time + seconds
    forward = sideways = 0.0
    x0, y0 = start[0], start[1]
    while sim.data.time < end:
        step = trot.tick()
        if step:
            sim.move_all(*step)
        sim.run_until(sim.data.time + 0.001)
        if not sim.upright():
            trot.stop()
            return {'vx': 0.0, 'vy': 0.0, 'wz': 0.0, 'fell': True}
        x, y, yaw = sim.heading()
        turned += math.atan2(math.sin(yaw - last), math.cos(yaw - last))
        forward += (x - x0) * math.cos(yaw) + (y - y0) * math.sin(yaw)
        sideways += -(x - x0) * math.sin(yaw) + (y - y0) * math.cos(yaw)
        last, x0, y0 = yaw, x, y
    trot.stop()
    return {'vx': forward / seconds, 'vy': sideways / seconds,
            'wz': math.degrees(turned) / seconds, 'fell': False}


def main():
    from leg_designs import BIOMIMETIC
    from squro_gait import SquroTrot
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--seconds', type=float, default=5.0)
    parser.add_argument('--friction', type=float, default=None, help='foot friction (model: 0.8)')
    parser.add_argument('--kp', type=float, default=1.0, help='servo stiffness scale')
    args = parser.parse_args()
    trot = SquroTrot(BIOMIMETIC)
    started = time.time()
    for profile in trot.profiles:
        row = []
        for direction in [d for d in ('f', 'b', 'l', 'r', 'fl', 'fr') if d in trot.trajectories[profile.key]]:
            result = walk(trot, profile.key, direction, args.seconds, args.friction, args.kp)
            if result['fell']:
                row.append(f'{direction} fell')
            elif direction in 'fb':
                row.append(f"{direction} {result['vx']:6.1f} mm/s")
            elif len(direction) == 2:
                row.append(f"{direction} {result['vx']:5.1f} mm/s {result['wz']:5.1f} deg/s")
            else:
                row.append(f"{direction} {result['wz']:5.1f} deg/s")
        print(f'{profile.title:20s} {getattr(profile, "stride", 0):5.1f} mm  ' + '   '.join(row), flush=True)
    print(f'({time.time() - started:.0f} s)')


if __name__ == '__main__':
    main()
