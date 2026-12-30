"""Plans random pick-and-place cycles twice, with joint interpolation only and with MoveIt, and
checks both for contact with the table, the obstacles and the arm itself. Needs no simulation.

    ros2 launch ur3e_moveit move_group.launch.py
    ros2 run ur3e_moveit compare_transits --count 20 --seed 0
"""

import argparse
import copy
import csv
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from ur3e_kinematics.kinematics import HOME
from ur3e_pick_place.grasp_poses import load_config
from ur3e_pick_place.planner import PlanError, plan_pick_place
from ur3e_vision.random_trials import random_layout
from ur3e_vision.settings import load_settings
from ur3e_vision.tools import TOOLS, grasp_of

from .planner import MoveItPlanner
from .scene import held_box, in_hand, load_scene


def spin(node):
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        pass


def wait(future, timeout):
    end = time.monotonic() + timeout
    while not future.done():
        if time.monotonic() > end:
            raise TimeoutError('no answer from MoveIt')
        time.sleep(0.001)
    return future.result()


def task(base_cfg, settings, tool, x, y, yaw):
    """The same task that sort_tools makes, for a tool at a pose in the Gazebo world."""
    point, heading = grasp_of(tool, x, y, yaw)
    cfg = copy.deepcopy(base_cfg)
    cfg['table_z'], cfg['grasp_height'] = settings['table_z'], settings['grasp_height']
    cfg['release_height'], cfg['keep_direction'] = cfg['grasp_height'] + 0.001, True
    cfg['instrument'] = {'x': -point[0], 'y': -point[1], 'yaw': np.degrees(heading) + 180.0}
    cfg['place'] = settings['slots'][tool.name]
    return cfg


def transits(segments, held):
    """(segment, tool in the hand) for every move that MoveIt plans."""
    load, result = None, []
    for segment in segments:
        if segment.kind == 'joint' and np.abs(segment.q[-1] - segment.q[0]).max() > 1e-3:
            result.append((segment, load))
        if segment.gripper_after == 'close':
            load = (held[0], in_hand(held[1], segment.q[-1]))
        elif segment.gripper_after == 'open':
            load = None
    return result


def blocked(planner, segments, held):
    """What the transit moves touch, one text per move that is not free."""
    hits = []
    for segment, load in transits(segments, held):
        try:
            planner.check(segment, load)
        except PlanError as error:
            hits.append(str(error))
    return hits


def travel(segments, held):
    """Time [s] of the transit moves and the way of all joints together [rad]."""
    moves = [segment for segment, _ in transits(segments, held)]
    return (sum(s.duration for s in moves),
            sum(np.abs(np.diff(s.q, axis=0)).sum() for s in moves))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--count', type=int, default=20, help='layouts with five tools each')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--scene', type=Path, help='instead of config/scene.yaml')
    parser.add_argument('--out', type=Path, default=Path('transits.csv'))
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('compare_transits')
    threading.Thread(target=spin, args=(node,), daemon=True).start()
    planner = MoveItPlanner(node, wait, load_scene(args.scene))
    planner.connect()
    settings, base_cfg = load_settings(), load_config()
    rng, rows = np.random.default_rng(args.seed), []
    for k in range(args.count):
        layout = random_layout(rng, settings)
        for tool in TOOLS:
            cfg = task(base_cfg, settings, tool, *layout[tool.name])
            held = held_box(tool, cfg['instrument']['x'], cfg['instrument']['y'],
                            cfg['instrument']['yaw'], cfg['table_z'])
            direct = plan_pick_place(cfg, HOME)
            hits = blocked(planner, direct, held)
            row = [args.seed, k, tool.name, len(transits(direct, held)), len(hits),
                   *travel(direct, held)]
            started = time.monotonic()
            try:
                around = planner.replan(direct, held)
                row += [1, *travel(around, held), time.monotonic() - started]
                note = 'ok'
            except PlanError as error:
                row += [0, np.nan, np.nan, time.monotonic() - started]
                note = str(error)
            rows.append(row)
            print(f'{k} {tool.name:13s} MoveIt: {note}, direct: {"; ".join(hits) or "free"}',
                  flush=True)
    with open(args.out, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['seed', 'layout', 'tool', 'transits', 'direct_blocked', 'direct_s',
                         'direct_rad', 'moveit_ok', 'moveit_s', 'moveit_rad', 'planning_s'])
        writer.writerows(rows)
    data = np.array([row[3:] for row in rows], float)
    print(f'direct: {int((data[:, 1] == 0).sum())} of {len(rows)} cycles free of contact\n'
          f'MoveIt: {int(data[:, 4].sum())} of {len(rows)} cycles free of contact, '
          f'median planning time {np.median(data[:, 7]):.1f} s\n'
          f'median transit time per cycle: direct {np.median(data[:, 2]):.1f} s, '
          f'MoveIt {np.nanmedian(data[:, 5]):.1f} s')
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
