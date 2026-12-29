# ur3e_vision_sim

Gazebo Harmonic cell for `ur3e_vision` on ROS 2 Jazzy: UR3e with the Hand-E, table and an
RGB-D camera 1.34 m above the table (1280 x 720, 60 degrees).

```bash
ros2 launch ur3e_vision_sim sim.launch.py [world:=tools] [gui:=false]
```

| World | Content |
|---|---|
| `tools` | Hemostat, scissors, forceps, scalpel and needle holder on the table |
| `dataset` | Two of each tool, moved around by `record_dataset` |
| `calibration` | ChArUco board, 8 x 5 squares of 50 mm |

| Topic or action | Type |
|---|---|
| `/camera/color/image_raw`, `/camera/depth/image_raw` | `sensor_msgs/Image`, depth in metres |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` |
| `/joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` |
| `/gripper_controller/gripper_cmd` | `control_msgs/GripperCommand` |

`scripts/generate_tools.py` writes the table picture and all tools but the hemostat.
`scripts/generate_worlds.py` writes the three worlds and the calibration board.
