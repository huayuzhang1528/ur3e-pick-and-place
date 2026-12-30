"""Scene geometry, and MoveIt itself: starts move_group and plans around a post."""

import signal
import subprocess
import threading

import numpy as np
import pytest
import rclpy
from moveit_msgs.msg import CollisionObject
from ur3e_kinematics.kinematics import HOME, fk
from ur3e_moveit.compare_transits import spin, task, transits, wait
from ur3e_moveit.planner import MoveItPlanner, dense, to_pose
from ur3e_moveit.scene import fixed_boxes, held_box, in_hand, load_scene, low_zones
from ur3e_pick_place.grasp_poses import load_config
from ur3e_pick_place.planner import PlanError, plan_pick_place
from ur3e_vision.settings import load_settings
from ur3e_vision.tools import TOOLS

SCENE = load_scene()
TOOL = {tool.name: tool for tool in TOOLS}


def cycle(name, x, y, yaw):
    """Direct plan and held tool for a tool at world pose x, y, yaw."""
    cfg = task(load_config(), load_settings(), TOOL[name], x, y, yaw)
    place = cfg['instrument']
    return (plan_pick_place(cfg, HOME),
            held_box(TOOL[name], place['x'], place['y'], place['yaw'], cfg['table_z']))


def test_table_top_and_low_zone():
    boxes, zones = fixed_boxes(SCENE), low_zones(SCENE)
    table_z = load_settings()['table_z']
    for name in ('main', 'left', 'right'):
        center, size = boxes[f'table_{name}']
        assert center[2] + size[2] / 2 == pytest.approx(table_z)
        center, size = zones[f'low_{name}']
        assert center[2] - size[2] / 2 == pytest.approx(table_z)


def test_held_box_covers_the_tool():
    """The box in base is where the tool lies in the world, which is turned by 180 degrees."""
    tool, x, y, yaw = TOOL['hemostat'], 0.05, 0.30, 0.7
    _, (size, T) = cycle('hemostat', x, y, yaw)
    assert np.allclose(T[:2, 3], [-x, -y])
    tip = T @ [0.0, -tool.size[1] / 2, 0.0, 1.0]
    expected = np.array([x, y]) + tool.size[1] / 2 * np.array([np.sin(yaw), -np.cos(yaw)])
    assert np.allclose(tip[:2], -expected)
    assert T[2, 3] + size[2] / 2 == pytest.approx(load_settings()['table_z'] + tool.height)


def test_held_box_moves_with_the_hand():
    segments, held = cycle('scissors', 0.0, 0.32, 0.4)
    q = segments[2].q[-1]
    assert np.allclose(fk(q) @ in_hand(held[1], q), held[1])


def test_to_pose_and_dense():
    for q in np.random.default_rng(0).uniform(-3, 3, (50, 6)):
        T, o = fk(q), to_pose(fk(q)).orientation
        x, y, z, w = o.x, o.y, o.z, o.w
        assert T[0, 0] == pytest.approx(1 - 2 * (y * y + z * z))
        assert T[1, 0] == pytest.approx(2 * (x * y + z * w))
        assert T[2, 1] == pytest.approx(2 * (y * z + x * w))
    path = dense(np.array([np.zeros(6), np.full(6, 0.5), np.full(6, 0.4)]))
    assert np.abs(np.diff(path, axis=0)).max() <= np.radians(2.0) + 1e-9
    assert np.allclose(path[-1], 0.4)


@pytest.fixture(scope='module')
def planner():
    server = subprocess.Popen(['ros2', 'launch', 'ur3e_moveit', 'move_group.launch.py'],
                              start_new_session=True)
    rclpy.init()
    node = rclpy.create_node('test_moveit')
    threading.Thread(target=spin, args=(node,), daemon=True).start()
    try:
        planner = MoveItPlanner(node, wait)
        planner.connect()
        yield planner
    finally:
        rclpy.try_shutdown()
        server.send_signal(signal.SIGINT)
        try:
            server.wait(15)
        except subprocess.TimeoutExpired:
            server.kill()


def free(planner, segments, held):
    try:
        for segment, load in transits(segments, held):
            planner.check(segment, load)
    except PlanError:
        return False
    return True


@pytest.mark.parametrize('name, pose', [('scissors', (0.0, 0.32, 0.4)),
                                        ('needle_holder', (-0.05, 0.33, -2.4))])
def test_goes_around_the_posts(planner, name, pose):
    direct, held = cycle(name, *pose)
    around = planner.replan(direct, held)
    assert not free(planner, direct, held)
    assert free(planner, around, held)
    assert [s.name for s in around] == [s.name for s in direct]
    assert [s.gripper_after for s in around] == [s.gripper_after for s in direct]
    for old, new in zip(direct, around):
        assert np.allclose(old.q[-1], new.q[-1])
        assert np.allclose(new.qd[[0, -1]], 0.0) or new.kind == 'cartesian'
    for a, b in zip(around, around[1:]):
        assert np.allclose(a.q[-1], b.q[0])


def test_wrist_can_pass_half_a_turn(planner):
    q = HOME + np.array([0, 0, 0, 0, 0, np.radians(250)])
    path = planner.transit('turn', q, HOME)
    assert np.allclose(path.q[0], q) and np.allclose(path.q[-1], HOME)
    assert np.abs(np.diff(path.q[:, 5])).max() < np.radians(30)


def test_goal_inside_a_post_fails(planner):
    center = SCENE['obstacles']['post_left']['center']
    segments, held = cycle('scissors', 0.0, 0.32, 0.4)
    planner.show({'on_the_tool': ([*held[1][:2, 3], center[2]], [0.04, 0.04, 0.3])})
    try:
        with pytest.raises(PlanError):
            planner.replan(segments, held)
    finally:
        planner.show({'on_the_tool': (center, [0.04, 0.04, 0.3])}, CollisionObject.REMOVE)
