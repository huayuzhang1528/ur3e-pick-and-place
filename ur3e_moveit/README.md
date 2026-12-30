# ur3e_moveit

Sorts the tools of `ur3e_vision` with obstacles on the table. MoveIt 2 plans the moves between
places, for ROS 2 Jazzy.

```bash
ros2 launch ur3e_moveit sort.launch.py [gui:=false]
```

## How it works

```
plan_pick_place():  HOME -> pregrasp -> grasp -> lift -> preplace -> place -> retreat -> HOME
                       joint        line      line    joint      line     line       joint
MoveIt:                path        checked   checked   path     checked  checked      path
```

1. The planner of `ur3e_pick_place` plans the whole cycle without knowing about obstacles. It
   chooses the grasp and all joint positions at the waypoints.
2. Every **joint** segment is replaced by a path from MoveIt between the same two joint positions.
   OMPL's RRTConnect searches it, MoveIt shortens it and gives it its timing.
3. The **lines** near a tool stay straight. Each of them is checked for contact.
4. Only when all segments are free of contact, the first one is sent to the arm controller.

| What MoveIt knows | How |
|---|---|
| Table and stand | Boxes in `config/scene.yaml` |
| Obstacles | Boxes in `config/scene.yaml`, 10 mm larger on every side. `sim.launch.py` puts the same boxes in Gazebo |
| The other tools on the table | Not one by one. Moves between places stay 40 mm above the table |
| The tool in the hand | A box fixed to `tool0`, from the closing to the opening of the gripper |
| The arm and the Hand-E | URDF of `ur3e_vision_sim`, collision pairs in `config/ur3e_hande.srdf.xacro` |

Two details matter:

- **Wrist 3.** `ur_description` lets this joint turn forever, so MoveIt takes 242 and -118 degrees
  for the same position. Here every segment has to start at the exact joint angles at which the last
  one ended. `move_group.launch.py` gives the joint the limits of `ur3e_kinematics`, two full turns.
- **Rounded corners.** The timing rounds the corners of a path, which can bring it back into
  contact. The timed path is therefore checked again, at least every 2 degrees, and if it touches
  something a new one is searched, up to five times.

| File | What it does |
|---|---|
| `scene.py` | Boxes for the table, the obstacles and the held tool |
| `planner.py` | Asks MoveIt for paths and checks for contact |
| `sort_tools.py` | The sorting node of `ur3e_vision` with this planner |
| `compare_transits.py` | Direct moves against MoveIt on random layouts, without Gazebo |
| `launch/move_group.launch.py` | The MoveIt planning server, it only plans |
| `launch/sim.launch.py`, `sort.launch.py` | Gazebo cell with the obstacles, without and with the sorting node |

## Results

![Grasped, lifted over the post, put down behind it](../media/around_obstacles.png)

[Video of one run](https://youtu.be/PYtIMx7Sepg), at twice the speed.

**In Gazebo**, two posts, random layouts with five tools each, seeds 1, 2 and 3:

| | |
|---|---|
| Tools in the right slot | 15 of 15 |
| Distance to the slot | median 0.4 mm, largest 2.4 mm |
| Contact with a post | none by the arm or the hand, checked with MoveIt along the recorded joint angles |

With the direct moves of `ur3e_vision` the hand runs into the posts: with seed 1 one tool was not
sorted, after three failed grasps.

```bash
ros2 launch ur3e_moveit sim.launch.py gui:=false
ros2 run ros_gz_bridge parameter_bridge /world/tools/set_pose@ros_gz_interfaces/srv/SetEntityPose
ros2 run ur3e_vision random_trials --count 1 --seed 1 --sorter ur3e_moveit
```

**Planning only**, 40 pick-and-place cycles, `compare_transits` with seeds 1 and 2:

| | Direct | MoveIt |
|---|---|---|
| Cycles free of contact, with the posts | 0 of 40 | 40 of 40 |
| Transit time per cycle, median | 12 s | 14 s |
| Planning time per cycle, median | | 2 s |

The posts stand right next to the direct way, so that every cycle has to go around them. Without
posts all 20 direct cycles that were tried are free of contact.

```bash
ros2 launch ur3e_moveit move_group.launch.py
ros2 run ur3e_moveit compare_transits --count 4 --seed 1
```

The path search is random: the way differs from run to run, and the hand may tilt while it carries
a tool. This part has not been run on the real robot.

## Test

```bash
colcon test --packages-select ur3e_moveit
```
