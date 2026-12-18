# RatBot MuJoCo model, resin feet (for gait_sim)

`gait_sim.py` and the full-model tests run on this model: the one built from the earlier Fusion
document `Q8bot_rev2_5_SQuRo_Leg` (resin feet, PA12 tail, no IMU). In RatBot-RL it is kept as
`mujoco/rat_robot_deprecated.xml`; this copy is the file as it was built (model name `rat_robot`).

The learned gaits, the turning tables and the get-up table were made on it. On the silicone model in
`../model/` (what the 3D view shows) the get-up no longer rolls the robot off its back or sides, and
the turning tables turn too slowly at servo stiffness x0.8 (spin 18 deg/s, curve 26 deg/s; the tests
ask for 25 and 30). Once those tables are made again on the silicone model, point `gait_sim.MODEL_FILE`
at `../model/rat_robot.xml` and delete this folder.

- `rat_robot.xml`: written by `build_sim_model.py` (RatBot-RL `mujoco/`) from `Q8bot_rev2_5_SQuRo_Leg`.
- `meshes/`: its 119 part meshes, from `mujoco/export/Q8bot_rev2_5_SQuRo_Leg/meshes`.

The joints are the same as the silicone model's, so `robot_view.Rig` maps the GUI's joint angles onto
both alike.
