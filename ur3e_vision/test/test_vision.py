"""Geometry, decoding and the network, without ROS and Gazebo."""

import json
from pathlib import Path

import cv2
import numpy as np
import pytest
from ur3e_pick_place.grasp_poses import load_config
from ur3e_pick_place.planner import plan_pick_place
from ur3e_kinematics.kinematics import HOME, fk
from ur3e_vision.calibrate import base_T_board, draw_board, locate_board
from ur3e_vision.camera import Camera
from ur3e_vision.detector import STRIDE, Detection, ToolDetector, decode
from ur3e_vision.settings import load_settings
from ur3e_vision.targets import Target, to_target
from ur3e_vision.tools import NAMES, TOOLS, grasp_of

SETTINGS = load_settings()
Z = SETTINGS['table_z']


@pytest.fixture
def camera():
    return Camera.load(SETTINGS['camera_file'])


@pytest.fixture
def tilted():
    """A camera that does not look straight down, so mistakes cannot cancel."""
    R = cv2.Rodrigues(np.array([0.25, -0.15, 0.4]))[0] @ np.diag([1.0, -1.0, -1.0])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, [-0.08, -0.69, 1.3]
    return Camera(np.array([[1100.0, 0, 640], [0, 1090.0, 360], [0, 0, 1]]), T)


def test_pixel_and_plane_are_inverse(tilted):
    for point in ([0.1, -0.3, 0.01], [-0.2, -0.1, 0.01]):
        pixel = tilted.project(point)[0]
        assert np.allclose(tilted.on_plane(pixel, 0.01), point, atol=1e-9)


def test_depth_gives_the_height(tilted):
    point = np.array([0.05, -0.25, 0.012])
    T = tilted.base_T_camera
    depth = ((point - T[:3, 3]) @ T[:3, :3])[2]
    assert tilted.height_at(tilted.project(point)[0], depth) == pytest.approx(0.012, abs=1e-9)


@pytest.mark.parametrize('heading', [-170, -60, 0, 45, 135])
def test_heading(tilted, heading):
    a = np.radians(heading)
    p = np.array([0.0, -0.3, 0.01])
    u = tilted.project([p, p + 0.01 * np.array([np.cos(a), np.sin(a), 0])])
    found = tilted.heading_on_plane(u[0], (u[1] - u[0]) / np.linalg.norm(u[1] - u[0]), 0.01)
    assert np.degrees(found) == pytest.approx(heading, abs=0.5)


def test_camera_file_round_trip(camera, tmp_path):
    camera.save(tmp_path / 'c.yaml', 'two\nlines')
    again = Camera.load(tmp_path / 'c.yaml')
    assert np.allclose(again.K, camera.K)
    assert np.allclose(again.base_T_camera, camera.base_T_camera, atol=1e-6)


def test_calibration_recovers_the_camera(tilted):
    pose = (0.05, -0.33, 170.0)
    board = base_T_board(*pose, 0.01)
    px = 1000
    picture = draw_board((8 * px // 10, 5 * px // 10))
    h, w = picture.shape
    corners = np.array([[0, 0, 0], [0.40, 0, 0], [0.40, 0.25, 0], [0, 0.25, 0]])
    seen = tilted.project(corners @ board[:3, :3].T + board[:3, 3]).astype(np.float32)
    H = cv2.getPerspectiveTransform(np.float32([[0, 0], [w, 0], [w, h], [0, h]]) - 0.5, seen)
    image = cv2.warpPerspective(picture, H, (1280, 720), flags=cv2.INTER_AREA, borderValue=200)
    camera_T_board, error, count = locate_board(cv2.cvtColor(image, cv2.COLOR_GRAY2BGR), tilted.K)
    found = board @ np.linalg.inv(camera_T_board)
    assert count == 28 and error < 0.3
    assert np.linalg.norm(found[:3, 3] - tilted.base_T_camera[:3, 3]) < 0.005


def test_decode_finds_the_peak_and_drops_the_weaker_neighbour():
    heat = np.zeros((3, 80, 128), np.float32)
    direction, offset = np.zeros((2, 80, 128), np.float32), np.zeros((2, 80, 128), np.float32)
    heat[1, 20, 30], heat[2, 21, 31], heat[0, 60, 100] = 0.9, 0.6, 0.7
    direction[:, 20, 30], offset[:, 20, 30] = (0, 2), (0.25, -0.25)
    peaks = decode(heat, direction, offset, 0.4)
    assert [p[0] for p in peaks] == [1, 0]
    assert np.allclose(peaks[0][2:], [30.25 * STRIDE, 19.75 * STRIDE, 0, 1])


def test_network_finds_the_tools_in_a_picture():
    """One picture from the validation set, with the labels the recorder wrote."""
    folder = Path(__file__).parent / 'data'
    labels = json.loads((folder / 'tools.json').read_text())
    image = cv2.imread(str(folder / 'tools.jpg'))
    h, w = image.shape[:2]
    found = ToolDetector(SETTINGS['model_file'], (0, 0, w, h), SETTINGS['threshold'])(image)
    assert sorted(d.name for d in found) == sorted(NAMES[c] for c, *_ in labels)
    for c, u, v, du, dv in labels:
        d = min((d for d in found if d.name == NAMES[c]), key=lambda d: np.hypot(*(d.pixel - (u, v))))
        assert np.hypot(*(d.pixel - (u, v))) < 3
        assert d.direction @ (du, dv) > np.cos(np.radians(5))


def detection(camera, name, x, y, heading):
    a, z = np.radians(heading), Z + next(t.height for t in TOOLS if t.name == name) / 2
    p, q = camera.project([[x, y, z], [x + 0.05 * np.cos(a), y + 0.05 * np.sin(a), z]])
    return Detection(name, 0.9, p, (q - p) / np.linalg.norm(q - p))


def test_target_position_and_checks(camera):
    top = camera.base_T_camera[2, 3]
    depth = np.full((720, 1280), top - Z - 0.008, np.float32)
    t = to_target(detection(camera, 'scissors', 0.05, -0.3, 120), depth, camera, SETTINGS)
    assert isinstance(t, Target)
    assert (t.x, t.y) == pytest.approx((0.05, -0.3), abs=1e-4)
    assert t.yaw == pytest.approx(120, abs=0.5)
    far = to_target(detection(camera, 'scissors', 0.05, -0.5, 120), depth, camera, SETTINGS)
    assert 'outside' in far
    flat = to_target(detection(camera, 'scissors', 0.05, -0.3, 0), depth + 0.008, camera, SETTINGS)
    assert 'height' in flat


def test_slots_are_outside_the_pick_area():
    area = SETTINGS['pick_area']
    assert set(SETTINGS['slots']) == set(NAMES)
    for slot in SETTINGS['slots'].values():
        assert not (area['x'][0] <= slot['x'] <= area['x'][1]
                    and area['y'][0] <= slot['y'] <= area['y'][1])


def test_every_pick_can_be_planned_and_keeps_the_tip_direction():
    """Random tools over the whole pick area. The turn of the hand between picking and placing
    must be the turn from the tool's heading to the heading of its slot."""
    rng = np.random.default_rng(3)
    area = SETTINGS['pick_area']
    count = 0
    while count < 60:
        x, y = rng.uniform(*area['x']), rng.uniform(*area['y'])
        if np.hypot(x, y) > area['max_radius']:
            continue
        name, heading = NAMES[count % len(NAMES)], rng.uniform(-180, 180)
        cfg = load_config()
        cfg.update(table_z=Z, instrument={'x': x, 'y': y, 'yaw': heading},
                   place=SETTINGS['slots'][name], keep_direction=True)
        cfg['grasp_height'] = SETTINGS['grasp_height']
        cfg['release_height'] = cfg['grasp_height'] + 0.001
        by_name = {s.name: s for s in plan_pick_place(cfg, HOME)}
        close = next(s for s in by_name.values() if s.gripper_after == 'close')
        release = next(s for s in by_name.values() if s.gripper_after == 'open')
        turn = fk(release.q[-1])[:3, :3] @ fk(close.q[-1])[:3, :3].T
        angle = np.degrees(np.arctan2(turn[1, 0], turn[0, 0]))
        wanted = SETTINGS['slots'][name]['yaw'] - heading
        assert abs((angle - wanted + 180) % 360 - 180) < 0.1
        count += 1


def test_grasp_point_turns_with_the_tool():
    point, heading = grasp_of(TOOLS[2], 0.1, 0.2, np.pi / 2)
    assert np.allclose(point, [0.1 - TOOLS[2].grasp[1], 0.2])
    assert heading == pytest.approx(0)
