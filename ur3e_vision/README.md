# ur3e_vision

Finds surgical tools with an RGB-D camera above the table and sorts them with the UR3e.

```
image -> ToolNet -> name, grasp pixel, tip direction -> camera model -> x, y, heading in base
      -> depth check -> pick and place -> look again, until the pick area is empty
```

| File | What it does |
|---|---|
| `tools.py` | The known tools: grasp point, size and thickness |
| `detector.py` | Runs the network with OpenCV and reads the detections from its output |
| `camera.py` | Pixels to points on the table and back |
| `calibrate.py` | Camera pose from one picture of a ChArUco board |
| `targets.py` | Detection to pick target, with the pick area and height checks |
| `sort_tools.py` | The node: look, choose, pick, place, repeat |
| `record_dataset.py` | Random tool layouts in Gazebo with exact labels |
| `random_trials.py` | Sorts random layouts and scores the result |
| `training/` | Network, training and evaluation (PyTorch) |

## Network

ToolNet is a small U-shaped convolutional network. It sees a 512 x 320 crop of the camera image
and returns, on a grid with 4 px cells, one heatmap per tool with a peak at the grasp point, a
unit vector towards the tip and the offset of the grasp point inside its cell. The direction
covers the full 360 degrees, so tools are put down with the tip pointing the same way.

It is trained only on images recorded in Gazebo. Each image is turned, scaled and shifted at
random, and gets random light, shadows, blur and noise. The robot runs the exported ONNX file with
OpenCV and does not need PyTorch.

## From pixel to pick

The camera pose comes from the calibration. The ray through the grasp pixel is cut with the
plane at half the tool's thickness, which gives x and y. The depth image is used as a check: the
surface at the grasp point must be 3 to 15 mm above the table, or the detection is ignored.

The hand turns by the angle between the tool's heading and the heading of its slot. Of the two
finger orientations that fit, the planner takes the one that turns the wrist less. If the gripper
closes on nothing, the arm goes back to HOME and looks again, up to three times per tool.

The fingertips close 1 mm above the table. Held higher, only the upper half of a thin tool is between
the fingers: the scalpel and the needle holder then turned by up to 70 degrees while they were
carried and were dragged along when the hand opened.

Pick area, slots and limits are in `config/vision.yaml`.

## Calibrate

```bash
ros2 launch ur3e_vision_sim sim.launch.py world:=calibration
ros2 run ur3e_vision calibrate --board-pose 0.0 -0.36 180
```

## Train

```bash
# 1. images with labels
ros2 launch ur3e_vision_sim sim.launch.py world:=dataset gui:=false
ros2 run ros_gz_bridge parameter_bridge /world/dataset/set_pose@ros_gz_interfaces/srv/SetEntityPose
ros2 run ur3e_vision record_dataset --out ~/tools_dataset/part1 --count 1500

# 2. network, with PyTorch, OpenCV and onnx installed
python3 training/train.py --data ~/tools_dataset --out models/tools.onnx
python3 training/evaluate.py --data ~/tools_dataset --model models/tools.onnx
```

A new tool needs a Gazebo model, one line in `tools.py`, a slot in `config/vision.yaml` and a new
training run.

## Test

```bash
colcon test --packages-select ur3e_vision
```

Sort random layouts and measure where every tool ends up:

```bash
ros2 launch ur3e_vision_sim sim.launch.py gui:=false
ros2 run ros_gz_bridge parameter_bridge /world/tools/set_pose@ros_gz_interfaces/srv/SetEntityPose
ros2 run ur3e_vision random_trials --count 7 --seed 1
```

## Results

**Sorting in Gazebo.** 21 random layouts with five tools each, seeds 1, 2 and 3. A tool counts as
sorted if it lies flat within 10 mm and 10 degrees of its slot.

| Tool | Sorted | Distance to the slot, median | largest | Angle, median | largest |
|---|---|---|---|---|---|
| hemostat | 21 of 21 | 0.6 mm | 1.7 mm | 0.7° | 0.8° |
| scissors | 21 of 21 | 0.3 mm | 1.6 mm | 0.5° | 0.7° |
| forceps | 21 of 21 | 0.2 mm | 4.3 mm | 0.3° | 0.4° |
| scalpel | 21 of 21 | 0.5 mm | 2.0 mm | 0.3° | 0.5° |
| needle holder | 21 of 21 | 0.6 mm | 4.3 mm | 1.7° | 1.9° |

**Detection** on 500 images that were not used for training:

| | |
|---|---|
| Tools found | 1501 of 1510, and all 1071 that are at least 40 px from the edge of the crop |
| False detections | 2, both next to the edge |
| Position error of the grasp point | median 0.32 mm, 95 % within 0.76 mm, largest 5.16 mm |
| Direction error | median 0.56°, 95 % within 1.97°, largest 16.3° |
| The same two at least 40 px from the edge | largest 1.40 mm and 3.00° |

**Calibration.** Reprojection error 0.04 px, points on the table within 0.05 mm.

