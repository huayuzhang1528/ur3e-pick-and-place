# Third-party parts

| Part | Used in | Source | License |
|---|---|---|---|
| DH table, `fk()`, `pose_error()`, `ik()` | `ur3e_kinematics/ur3e_kinematics/kinematics.py` | [UR3e curve tracer](https://github.com/rishimehta17/Project_2_Example_ur3e_curve_tracer), Rishi Mehta, package maintainer Shruti Khetade | MIT |
| Lab table, stand and robot setup, world file | `ur3e_hande_sim/urdf/ur3e_hande.urdf.xacro`, `ur3e_hande_macro.xacro`, `worlds/pick_place_table.sdf` | `enpm662_description` and `enpm662_gazebo` in [enpm662_mrc](https://github.com/rishimehta17/enpm662_mrc), maintainer Ivan Penskiy. Changed: Hand-E instead of the suction cup, hemostat instead of the cubes | [BSD-3-Clause](licenses/BSD-3-Clause_maryland_robotics_center.txt) |
| Hand-E links and joints | `ur3e_hande_sim/urdf/robotiq_hande_gz.xacro`, also used by `ur3e_vision_sim` | [robotiq_hande_description](https://github.com/AGH-CEAI/robotiq_hande_description), Maciej Aleksandrowicz. Changed: comments and mimic tag removed | [Apache-2.0](licenses/Apache-2.0_robotiq_hande_description.txt) |
| UR3e reference URDF | `ur3e_kinematics/data/ur3e_reference.urdf` | Generated from [ENME480_mrc](https://github.com/MarylandRoboticsCenter/ENME480_mrc) and [ur_description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description) | BSD-3-Clause |
| Controller settings | `ur3e_hande_sim/config/ur3e_hande_controllers.yaml` | [ur_simulation_gz](https://github.com/UniversalRobots/Universal_Robots_ROS2_GZ_Simulation), Hand-E controllers added | BSD-3-Clause |
| Hemostat mesh | `ur3e_hande_sim/models/hemostat/meshes/hemostat.stl` | Third-party CAD model, believed to be "Surgical Hemostat" by [David Parrott](https://grabcad.com/david.parrott-1/models) on GrabCAD. The collision model is part of this project | GrabCAD terms, non-commercial use |
