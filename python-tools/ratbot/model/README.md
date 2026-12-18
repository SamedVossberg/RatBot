# RatBot MuJoCo model

The GUI's 3D view (`ratbot/robot_view.py`) shows this model, the same one the
simulation and the reinforcement-learning training use.

- `rat_robot.xml`: copied unchanged from `mujoco/rat_robot.xml` in
  [RatBot-RL](https://github.com/SamedVossberg/RatBot-RL) (commit c38bb14), written by
  `mujoco/build_sim_model.py` from the Fusion document `Q8bot_rev2_5_SQuRo_Leg_silicone`: silicone
  socks on the feet, the silicone tail on its support, the BNO085 IMU under its cover (see that
  repository's `mujoco/README.md` for the pipeline and what the build adds to the CAD export).
- `meshes/`: the 148 part meshes from `mujoco/export/Q8bot_rev2_5_SQuRo_Leg_silicone/meshes`.

The joints are the same as in the earlier document `Q8bot_rev2_5_SQuRo_Leg` (resin feet, PA12 tail,
no IMU), so the leg kinematics, gait tables and joint conventions carry over; the parts have new names.

`gait_sim.py` and the full-model tests still run on the resin-feet model in `../model_resin/`, which
the learned, turning and get-up tables were made on (see its README).

The view only poses the model, it does not simulate it, so the actuators and sensors in the file go
unused. It sets the body down on the feet's contact geometry, and adds its own floor, lights and
backdrop when loading.

To update after a new Fusion export, rebuild the model in RatBot-RL, then copy both again (from this
repository's root, with RatBot-RL checked out next to it):

```bash
cp ../RatBot-RL/mujoco/rat_robot.xml python-tools/ratbot/model/
rsync -a --delete ../RatBot-RL/mujoco/export/Q8bot_rev2_5_SQuRo_Leg_silicone/meshes/ python-tools/ratbot/model/meshes/
```

On loading, the view reads the servo directions, the CAD pose and the feet's contact geoms from the
model and checks that the leg linkages close; a model that does not fit the GUI's leg kinematics is
refused, and the GUI shows its schematic instead.
