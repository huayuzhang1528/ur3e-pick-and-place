"""The tools the system knows. Used by the dataset recorder, the training and the robot.

A tool's own frame has its origin in the centre, y along the long axis and the tip at -y.
`grasp` is the point the fingers close on, in that frame [m]. `height` is the thickness.
"""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Tool:
    name: str
    grasp: tuple
    size: tuple          # width (x), length (y) [m]
    height: float


TOOLS = (
    Tool('hemostat', (0.0065, -0.0285), (0.073, 0.127), 0.0086),
    Tool('scissors', (0.0, -0.0180), (0.068, 0.140), 0.0070),
    Tool('forceps', (0.0, 0.0150), (0.016, 0.130), 0.0090),
    Tool('scalpel', (0.0, 0.0200), (0.011, 0.140), 0.0065),
    Tool('needle_holder', (0.0, -0.0400), (0.052, 0.150), 0.0080),
)
NAMES = tuple(t.name for t in TOOLS)


def rotation(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


def grasp_of(tool, x, y, yaw):
    """Grasp point and heading (direction of the tip) of a tool lying at x, y, yaw."""
    point = np.array([x, y]) + rotation(yaw) @ np.array(tool.grasp)
    return point, yaw - np.pi / 2
