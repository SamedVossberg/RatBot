# RatBot MuJoCo model

The GUI's 3D view (`ratbot/robot_view.py`) shows this model, the same one the
simulation and the reinforcement-learning training use.

- `rat_robot.xml`: copied unchanged from `robot/mujoco/rat_robot.xml`, written by
  `robot/mujoco/build_sim_model.py` from the Fusion document `Q8bot_rev2_5_SQuRo_Leg`
  (see `robot/mujoco/README.md` for the pipeline and what the build adds to the CAD export).
- `meshes/`: the 119 part meshes from `robot/mujoco/export/Q8bot_rev2_5_SQuRo_Leg/meshes`.

The view only poses the model, it does not simulate it, so the collision geometry, actuators
and sensors in the file go unused. It adds its own floor, lights and backdrop when loading.

To update after a new Fusion export, rebuild the model in `robot/mujoco`, then copy both again:

```bash
cp ../robot/mujoco/rat_robot.xml python-tools/ratbot/model/
rsync -a --delete ../robot/mujoco/export/Q8bot_rev2_5_SQuRo_Leg/meshes/ python-tools/ratbot/model/meshes/
```

On loading, the view reads the servo directions and the CAD pose from the model and checks that
the leg linkages close; a model that does not fit the GUI's leg kinematics is refused, and the
GUI shows its schematic instead.
