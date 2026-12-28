# UR3e Pick and Place

A UR3e arm with a Robotiq Hand-E gripper picks up a surgical hemostat from a table, lifts
it, carries it and puts it down at a set place. The full task runs in Gazebo on ROS 2
Humble. The recorded arm motion was also played on a real UR3e.

![Gazebo, camera above the table: start, lifted, placed](media/gazebo_pick_place.png)

![The arm motion on the real UR3e](media/real_robot.jpg)

## Demo videos

- [Pick and place in Gazebo](https://youtu.be/y8TAulMdwqs)
- [Arm motion on the real UR3e](https://youtu.be/ZAM5sSqVsRQ)

## How it works

```
HOME -> pregrasp -> grasp -> [close] -> lift -> preplace -> place -> [open] -> retreat -> HOME
```

| Package | What it does |
|---|---|
| `ur3e_kinematics` | DH model, forward kinematics, two inverse kinematics solvers, validation and workspace study. See [docs/kinematics](docs/kinematics/README.md) |
| `ur3e_hande_sim` | Gazebo world, UR3e with the Hand-E, force-limited finger control and one gripper action for both fingers. See its [README](ur3e_hande_sim/README.md) |
| `ur3e_pick_place` | Grasp poses, timed joint trajectories and the state machine that drives the arm and the gripper. See its [README](ur3e_pick_place/README.md) |

- **Motion.** Moves between places are interpolated in joint space. Moves near the hemostat
  are straight vertical lines, with inverse kinematics solved at every point. Quintic timing
  gives zero velocity and acceleration at both ends of each segment.
- **Safety.** Nothing is sent to the arm if an IK solution fails, a joint leaves its limits
  or two neighbouring points are more than 5 degrees apart. The task stops if the gripper
  closes on nothing.
- **Grasp.** The collision model of the hemostat is six boxes that follow its outline, so the
  50 mm gripper can close on the 11 mm wide box joint.

## Results

| Check | Result |
|---|---|
| Forward kinematics against the URDF, 2000 random poses | at most 1.4e-7 mm |
| Forward kinematics against the pose in Gazebo, 8 poses | at most 1.3 µm |
| Jacobian IK along a 10 cm circle in 8 s | at most 0.038 mm |
| Grasp in Gazebo | fingers stop at 11.1 to 11.2 mm, hemostat put down within 1 mm of the expected place |
| Real UR3e | the whole recorded motion ran without a stop or an error. The gripper is not part of this run |

![Jacobian IK along a circle](docs/kinematics/figures/velocity_ik_circle.png)

## Requirements

- Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress, `ur_robot_driver` and `ur_simulation_gz`.
- [enpm662_mrc](https://github.com/rishimehta17/enpm662_mrc): a Docker environment with all of
  the above and the packages `enpm662_description` (lab table) and `enpm662_gazebo` (base
  launch file) that the simulation uses.
- [robotiq_hande_description](https://github.com/AGH-CEAI/robotiq_hande_description),
  version `v0.1.1-humble`. Newer versions renamed files that the simulation needs.

## Build

Build the image and start a container as described in `enpm662_mrc`. Inside the container:

```bash
cd ~/enpm662_ws/src
git clone https://github.com/huayuzhang1528/ur3e-pick-and-place.git
git clone -b v0.1.1-humble https://github.com/AGH-CEAI/robotiq_hande_description.git
cd ~/enpm662_ws
colcon build --symlink-install
source install/setup.bash
```

Offline tests, no simulation needed:

```bash
colcon test --packages-select ur3e_kinematics ur3e_pick_place
colcon test-result --verbose
```

## Run

Terminal 1, the simulation. Wait about 30 s until the robot and its controllers are loaded.

```bash
ros2 launch ur3e_hande_sim pick_place_sim.launch.py
```

Terminal 2, the task:

```bash
ros2 run ur3e_pick_place pick_place --ros-args -p use_sim_time:=true -p gripper:=hande
```

It ends with `pick and place finished` and writes a log to
`~/.ros/ur3e_pick_place/<date-time>`. Plot it with:

```bash
ros2 run ur3e_pick_place plot_plan --run ~/.ros/ur3e_pick_place/<date-time>
```

Put the hemostat back before running the task again:

```bash
ign service -s /world/pick_place_table/set_pose --reqtype ignition.msgs.Pose \
  --reptype ignition.msgs.Boolean --timeout 3000 \
  --req 'name: "hemostat", position: {x: 0.20, y: 0.30, z: 0.780}, orientation: {w: 1}'
```

Positions, heights and timing are set in `ur3e_pick_place/config/pick_place.yaml`.

## Real robot

[trajectory/pick_place.csv](trajectory/pick_place.csv) is the arm motion recorded in Gazebo:
six joint angles at 20 Hz, 564 rows, 28.1 s, largest joint speed 0.86 rad/s. It was checked and
played with [ur3e_traj_tools](https://github.com/rishimehta17/ur3e_traj_tools), first in Gazebo
and then on the robot.

![Joint angles and flange height](media/trajectory.png)

## Credits and license

The code is under the MIT license, as declared in each `package.xml`. The UR3e DH table, the
basic FK and the single-pose IK come from Rishi Mehta's
[UR3e curve tracer](https://github.com/rishimehta17/Project_2_Example_ur3e_curve_tracer).
All third-party parts and their licenses are listed in [THIRD_PARTY.md](THIRD_PARTY.md).
