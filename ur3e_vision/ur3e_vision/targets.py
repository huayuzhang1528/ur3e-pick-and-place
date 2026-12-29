"""Turns a detection in the image into a pick target in the robot frame (no ROS)."""

from dataclasses import dataclass

import numpy as np

from .tools import TOOLS

HEIGHT = {t.name: t.height for t in TOOLS}


@dataclass
class Target:
    name: str
    score: float
    x: float
    y: float
    yaw: float           # direction of the tip about base z [deg]


def surface_height(pixel, depth, camera, radius=4):
    """Highest surface next to the pixel, in base. The grasp point can lie in a gap of the
    tool, as between the arms of the forceps, so its neighbours are looked at too."""
    u, v = (int(round(p)) for p in pixel)
    patch = depth[max(v - radius, 0):v + radius + 1, max(u - radius, 0):u + radius + 1]
    patch = patch[np.isfinite(patch) & (patch > 0)]
    if patch.size == 0:
        return None
    return camera.height_at(pixel, float(np.percentile(patch, 5)))


def to_target(detection, depth, camera, settings):
    """A Target, or a text that says why this detection is not picked up."""
    z = settings['table_z'] + HEIGHT[detection.name] / 2
    x, y, _ = camera.on_plane(detection.pixel, z)
    area = settings['pick_area']
    if not (area['x'][0] <= x <= area['x'][1] and area['y'][0] <= y <= area['y'][1]
            and np.hypot(x, y) <= area['max_radius']):
        return f'outside the pick area at {x:.3f}, {y:.3f}'
    top = surface_height(detection.pixel, depth, camera)
    low, high = settings['height_range']
    if top is None or not low <= top - settings['table_z'] <= high:
        height = 'unknown' if top is None else f'{(top - settings["table_z"]) * 1000:.1f} mm'
        return f'height above the table is {height}'
    yaw = np.degrees(camera.heading_on_plane(detection.pixel, detection.direction, z))
    return Target(detection.name, detection.score, float(x), float(y), float(yaw))
