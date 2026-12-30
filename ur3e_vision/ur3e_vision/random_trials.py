"""Sorts randomly placed tools again and again in Gazebo and checks where they end up.

    ros2 launch ur3e_vision_sim sim.launch.py gui:=false
    ros2 run ros_gz_bridge parameter_bridge \
        /world/tools/set_pose@ros_gz_interfaces/srv/SetEntityPose
    ros2 run ur3e_vision random_trials --count 10 --seed 0

A tool counts as sorted if it lies flat, its grasp point is within 10 mm of its slot and its
tip points within 10 degrees of the slot's direction. The poses come from the simulator and
are used only for this check, never by the sorting node.
"""

import argparse
import csv
import json
import subprocess
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose

from .settings import load_settings
from .tools import NAMES, TOOLS, grasp_of

MAX_DISTANCE, MAX_ANGLE, MAX_TILT = 0.010, 10.0, 5.0


def footprint(tool, x, y, yaw, margin=0.01):
    return ((x * 1000, y * 1000), ((tool.size[0] + margin) * 1000, (tool.size[1] + margin) * 1000),
            np.degrees(yaw))


def fingers(tool, x, y, yaw):
    """Space the open gripper needs around the grasp point: 110 x 35 mm."""
    point, _ = grasp_of(tool, x, y, yaw)
    return ((point[0] * 1000, point[1] * 1000), (110.0, 35.0), np.degrees(yaw))


def overlap(a, b):
    return cv2.rotatedRectangleIntersection(a, b)[0] != cv2.INTERSECT_NONE


def random_layout(rng, settings):
    """World poses {name: (x, y, yaw)} with every grasp point in the pick area and enough
    space around each tool for the gripper."""
    area = settings['pick_area']
    while True:
        layout, taken = {}, []
        for tool in rng.permutation(np.array(TOOLS, dtype=object)):
            for _ in range(200):
                yaw = rng.uniform(-np.pi, np.pi)
                gx, gy = rng.uniform(*area['x']), rng.uniform(*area['y'])    # in base
                offset, _ = grasp_of(tool, 0.0, 0.0, yaw)
                x, y = -gx - offset[0], -gy - offset[1]                      # in world
                inner = (area['x'][0] + 0.01 < gx < area['x'][1] - 0.01
                         and area['y'][0] + 0.01 < gy < area['y'][1] - 0.01
                         and np.hypot(gx, gy) < area['max_radius'] - 0.01)
                body, hand = footprint(tool, x, y, yaw), fingers(tool, x, y, yaw)
                if inner and not any(overlap(body, b) or overlap(body, h) or overlap(hand, b)
                                     for b, h in taken):
                    layout[tool.name] = (x, y, yaw)
                    taken.append((body, hand))
                    break
        if len(layout) == len(TOOLS):
            return layout


def score(tool, position, quaternion, settings):
    """Offset in base [m], angle [deg] and tilt [deg] between where the tool is and its slot."""
    x, y, z, w = quaternion
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (x * x + y * y), -1, 1)))
    point, heading = grasp_of(tool, position[0], position[1], yaw)
    slot = settings['slots'][tool.name]
    error = np.array([-point[0] - slot['x'], -point[1] - slot['y']])
    angle = (np.degrees(heading) + 180.0 - slot['yaw'] + 180.0) % 360.0 - 180.0
    return error, abs(angle), tilt


class Trials:
    def __init__(self, settings):
        self.settings = settings
        self.node = rclpy.create_node('random_trials')
        self.client = self.node.create_client(SetEntityPose, '/world/tools/set_pose')
        if not self.client.wait_for_service(30.0):
            raise SystemExit('no /world/tools/set_pose service, see the usage above')

    def poses(self):
        """{model: (position, quaternion)} as Gazebo knows them now."""
        text = subprocess.run(['gz', 'topic', '-e', '-n', '1', '--json-output', '-t',
                               '/world/tools/dynamic_pose/info'],
                              capture_output=True, text=True, timeout=60, check=True).stdout
        return {p['name']: (tuple(p['position'].get(k, 0.0) for k in 'xyz'),
                            tuple(p['orientation'].get(k, 0.0) for k in 'xyzw'))
                for p in json.loads(text.splitlines()[0])['pose'] if p['name'] in NAMES}

    def place(self, layout):
        for tool in TOOLS:
            x, y, yaw = layout[tool.name]
            request = SetEntityPose.Request(entity=Entity(name=tool.name, type=Entity.MODEL))
            p = request.pose
            p.position.x, p.position.y = float(x), float(y)
            p.position.z = self.settings['world_table_top'] + tool.height / 2 + 0.002
            p.orientation.z, p.orientation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2))
            future = self.client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
            if not future.done() or not future.result().success:
                raise RuntimeError('Gazebo did not move a tool')


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--count', type=int, default=10)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--out', type=Path, default=Path('trials.csv'))
    parser.add_argument('--sorter', default='ur3e_vision', metavar='PACKAGE',
                        help='package whose sort_tools is run, ur3e_vision or ur3e_moveit')
    args = parser.parse_args()
    settings = load_settings()
    rclpy.init()
    trials = Trials(settings)
    rng = np.random.default_rng(args.seed)
    rows, good = [], 0
    for k in range(args.count):
        trials.place(random_layout(rng, settings))
        time.sleep(2.0)
        started = time.monotonic()
        node = subprocess.run(['ros2', 'run', args.sorter, 'sort_tools', '--ros-args',
                               '-p', 'use_sim_time:=true', '-p',
                               'controller_action:=/joint_trajectory_controller/'
                               'follow_joint_trajectory'], capture_output=True, text=True)
        time.sleep(2.0)
        poses = trials.poses()
        for tool in TOOLS:
            error, angle, tilt = score(tool, *poses[tool.name], settings)
            distance = float(np.hypot(*error))
            ok = distance < MAX_DISTANCE and angle < MAX_ANGLE and tilt < MAX_TILT
            good += ok
            rows.append([args.seed, k, tool.name, int(ok), round(distance * 1000, 2),
                         *np.round(error * 1000, 2),
                         round(angle, 2), round(tilt, 2)])
            print(f'trial {k} {tool.name:13s} {"ok  " if ok else "FAIL"} {distance * 1000:5.1f} mm '
                  f'({error[0] * 1000:+.1f}, {error[1] * 1000:+.1f}) '
                  f'{angle:5.1f} deg, tilt {tilt:.1f}', flush=True)
        print(f'  exit code {node.returncode}, {time.monotonic() - started:.0f} s', flush=True)
        if node.returncode:
            print('\n'.join((node.stdout + node.stderr).splitlines()[-15:]), flush=True)
    with open(args.out, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['seed', 'trial', 'tool', 'sorted', 'distance_mm', 'x_mm', 'y_mm',
                         'angle_deg', 'tilt_deg'])
        writer.writerows(rows)
    print(f'{good} of {len(rows)} tools sorted')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
