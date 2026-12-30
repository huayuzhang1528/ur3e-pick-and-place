"""The surroundings of the robot as boxes (no ROS). Everything is in the robot frame `base`."""

from pathlib import Path

import numpy as np
import yaml
from ur3e_kinematics.kinematics import fk


def package_dir():
    source = Path(__file__).resolve().parents[1]
    if (source / 'config' / 'scene.yaml').exists():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('ur3e_moveit'))


def load_scene(path=None):
    with open(Path(path).expanduser() if path else package_dir() / 'config' / 'scene.yaml') as f:
        return yaml.safe_load(f)


def fixed_boxes(scene):
    """{name: (center, size)} of the table and the obstacles, obstacles with their margin."""
    boxes = {f'table_{name}': (box['center'], box['size']) for name, box in scene['table'].items()}
    for name, box in (scene['obstacles'] or {}).items():
        boxes[name] = (box['center'], [s + 2 * scene['margin'] for s in box['size']])
    return boxes


def low_zones(scene):
    """Boxes on the table tops that only transit moves have to stay out of."""
    zones = {}
    for name, box in scene['table'].items():
        (x, y, z), (length, width, height) = box['center'], box['size']
        zones[f'low_{name}'] = ([x, y, z + height / 2 + scene['low_zone'] / 2],
                                [length, width, scene['low_zone']])
    zones.pop('low_stand', None)        # lies under the boards
    return zones


def held_box(tool, x, y, yaw, table_z, gap=0.002):
    """Size and pose in base of the box around a tool that lies with its grasp point at x, y and
    its tip in direction yaw [deg]. The box starts a little above the table, so that lifting the
    tool or putting it down does not count as a collision."""
    c, s = np.cos(np.radians(yaw + 90)), np.sin(np.radians(yaw + 90))      # the tip is at -y
    T = np.eye(4)
    T[:2, :2] = [[c, -s], [s, c]]
    T[:2, 3] = np.array([x, y]) - T[:2, :2] @ np.array(tool.grasp)
    T[2, 3] = table_z + (gap + tool.height) / 2
    return [*tool.size, tool.height - gap], T


def in_hand(T_base_box, q_grasp):
    """Pose of the box in tool0 when it is grasped at joint angles q_grasp."""
    return np.linalg.inv(fk(q_grasp)) @ T_base_box
