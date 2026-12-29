# ur3e_hande_sim

Gazebo Fortress world for ROS 2 Humble: a UR3e with a Robotiq Hand-E on a lab table and a
surgical hemostat. It uses the base launch file `enpm662_gazebo/enpm662_ur3e_cubes.launch.py`
with this package's robot description (Hand-E instead of the suction cup), controllers and
world.

```bash
ros2 launch ur3e_hande_sim pick_place_sim.launch.py
```

Optional: `gazebo_gui:=false` runs without the Gazebo window, `launch_rviz:=true` opens RViz.

| What | Value |
|---|---|
| Hemostat pose (world) | x 0.20, y 0.30, lying flat, long axis along world y |
| Same pose in the robot frame `base` | about (-0.20, -0.30), 0.36 m from the base axis |
| Table top | world z = 0.773 (stand 0.755 + 18 mm board); robot base at z = 0.766 |
| Hemostat size | 73 x 127 x 8.6 mm, 0.05 kg |

The collision model is six boxes that follow the outline (jaws, box joint, two shanks, two
rings), so a parallel gripper can close on the 11 mm wide jaws or box joint. A single box
around the whole instrument would be 73 mm wide, more than the Hand-E's 50 mm stroke.

## Hand-E

| Item | Value |
|---|---|
| Mounting | on `tool0`, links and meshes from `robotiq_hande_description` |
| TCP | `robotiq_hande_end`, 156.5 mm from `tool0` along tool z (`HANDE_TCP_Z` in `ur3e_kinematics`, checked with TF) |
| Fingers | move along tool x; joint 0.0 m = closed, 0.025 m = open (50 mm gap) |
| Gripper action | `/gripper_controller/gripper_cmd`, `control_msgs/action/GripperCommand`, `max_effort` = force per finger [N] |
| Arm action | `/scaled_joint_trajectory_controller/follow_joint_trajectory` |

How the gripper works in Gazebo, and why:

* Each finger has its own effort-controlled `GripperActionController` (`hande_left_controller`,
  `hande_right_controller`); `scripts/hande_gripper_server.py` offers the one action above and
  sends every goal to both. With a position interface, `ign_ros2_control` drives the finger with
  a velocity servo that has no force limit, and the fingers pushed through the hemostat. With
  effort control and the URDF mimic tag, the right finger did not move, because
  `ign_ros2_control` on Humble does not pass effort commands to a mimic joint.
* The two finger controllers never start at exactly the same time, so when the hand opens, the
  finger that is still closing can push the object several millimetres to the side. With the
  parameter `relax_before_opening` the server first makes both fingers hold their position
  without force, then opens. `ur3e_vision_sim` uses it.
* `urdf/robotiq_hande_gz.xacro` is the Hand-E macro without its comments and mimic tag. The
  base launch file passes `robot_description` without `ParameterValue`, so a comment that
  contains a colon followed by a space makes the launch fail.

Tested without the Gazebo window, with the `ur3e_pick_place` node, twice: all 8 segments succeed,
the fingers stop at 11.1 to 11.2 mm on the 11.2 mm wide box joint, the hemostat is lifted
to 0.20 m above the table and put down within 1 mm of the expected place.
