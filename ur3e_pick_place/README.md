# ur3e_pick_place

Plans the pick-and-place motion and drives the arm and the gripper. It uses the kinematics of
`ur3e_kinematics` (IK, FK and the Hand-E tool offset).

## The task

```
HOME -> pregrasp -> grasp -> [close] -> lift -> preplace -> place -> [open] -> retreat -> HOME
         (joint)    (line)             (line)   (joint)     (line)            (line)    (joint)
```

* **joint** segments: joint-space interpolation between two IK solutions (transit moves).
* **line** segments: the TCP moves in a straight vertical line; every point is solved with
  `ik_tcp_checked()` seeded from the previous point.
* Every segment uses quintic timing (zero velocity and acceleration at both ends). The robot
  stops at each waypoint, where the gripper acts.
* The tool points straight down. The yaw is the direction the fingers close in, set to the
  instrument axis + 90 deg. The planner picks yaw or yaw + 180 deg, whichever turns the
  wrist less.
* Safety: the planner fails, and nothing is sent, if any IK fails, a joint leaves its limits,
  two consecutive points differ by more than 5 deg, or a segment misses its goal. The node
  stops if the controller rejects a goal or returns an error, or if the gripper closes on
  nothing.

All task numbers are in [`config/pick_place.yaml`](config/pick_place.yaml), in the robot frame
`base` (= `base_link` turned 180 deg about z; in Gazebo, base (x, y) = world (-x, -y)).
Reach with the tool pointing down: about 0.45 m from the base axis at the 0.20 m transit
height, so keep instruments and trays within ~0.42 m.

## Files

| File | What it does | Needs ROS? |
|---|---|---|
| `ur3e_pick_place/grasp_poses.py` | Loads the config, computes the six TCP waypoints | no |
| `ur3e_pick_place/planner.py` | Waypoints to timed joint trajectories, safety checks | no |
| `ur3e_pick_place/gripper.py` | `StubGripper` (logs only), `HandEGripper` (GripperCommand action) | Hand-E only |
| `ur3e_pick_place/pick_place_node.py` | State machine node, sends `FollowJointTrajectory` goals, writes the run log | yes |
| `ur3e_pick_place/mock_controller.py` | Stand-in arm controller for testing without Gazebo | yes |
| `ur3e_pick_place/plot_plan.py` | Plots a plan or a recorded run | no |
| `launch/mock.launch.py` | Mock controller and task | yes |
| `launch/sim.launch.py` | Gazebo with the UR3e from `ur_simulation_gz`, stub gripper. Written for ROS 2 Jazzy | yes |
| `worlds/pick_place.sdf` | World for `sim.launch.py`: a 25 mm cube and a tray plate | |
| `test/test_planning.py` | Offline tests | no |

## Run

With the Hand-E in Gazebo: see the [top-level README](../README.md).

Without Gazebo:

```bash
ros2 run ur3e_pick_place plot_plan                           # plot the planned cycle to plan.png
ros2 launch ur3e_pick_place mock.launch.py log_dir:=/tmp/run1  # whole ROS pipeline, mock controller
ros2 run ur3e_pick_place plot_plan --run /tmp/run1           # writes /tmp/run1/run.png
```

Each run writes `measured.csv` (joint angles and finger position over time) and `events.csv`
(segments and gripper events) to `log_dir`, by default `~/.ros/ur3e_pick_place/<date-time>`.

## Gripper interface

| Item | Value |
|---|---|
| Action | `/gripper_controller/gripper_cmd`, `control_msgs/action/GripperCommand` |
| Command | finger joint position: open `0.025` m (50 mm gap), closed `0.0` m, `max_effort` 60 N |
| Joint state | `robotiq_hande_left_finger_joint` on `/joint_states`, used to check the grasp |
| Arm controller | `/scaled_joint_trajectory_controller/follow_joint_trajectory`, node parameter `controller_action` |
| TCP | `robotiq_hande_end`, 156.5 mm from `tool0` along tool z |
| Finger closing direction | tool x-axis |
| Robot placement | robot base at world z = 0.766 m, table top at base z = +6.75 mm (`table_z`) |
