"""Pinhole camera above a flat table: pixels to points in the robot frame and back.

The pose is stored as the 4x4 transform base_T_camera, with the usual optical axes
(z forward, x right, y down).
"""

from dataclasses import dataclass

import numpy as np
import yaml


@dataclass
class Camera:
    K: np.ndarray                # 3x3 intrinsics
    base_T_camera: np.ndarray    # 4x4

    @classmethod
    def load(cls, path):
        with open(path) as f:
            data = yaml.safe_load(f)
        return cls(np.array(data['K'], float).reshape(3, 3),
                   np.array(data['base_T_camera'], float).reshape(4, 4))

    def save(self, path, note=''):
        data = {'K': [[float(v) for v in row] for row in self.K],
                'base_T_camera': [[round(float(v), 7) for v in row] for row in self.base_T_camera]}
        with open(path, 'w', newline='\n') as f:
            f.write(''.join(f'# {line}\n' for line in note.splitlines()))
            yaml.safe_dump(data, f, sort_keys=False, default_flow_style=None)

    def project(self, points):
        """Points in base (n, 3) -> pixels (n, 2)."""
        points = np.atleast_2d(np.asarray(points, float))
        R, t = self.base_T_camera[:3, :3], self.base_T_camera[:3, 3]
        p = (points - t) @ R                       # R^T (p - t), written for rows
        uvw = p @ self.K.T
        return uvw[:, :2] / uvw[:, 2:]

    def on_plane(self, pixel, z):
        """The point in base where the ray through `pixel` meets the plane height z."""
        ray = np.linalg.solve(self.K, [pixel[0], pixel[1], 1.0])
        ray = self.base_T_camera[:3, :3] @ ray
        origin = self.base_T_camera[:3, 3]
        return origin + ray * (z - origin[2]) / ray[2]

    def heading_on_plane(self, pixel, direction, z):
        """Angle about base z of an image direction (du, dv) at `pixel`, on the plane."""
        pixel = np.asarray(pixel, float)
        a = self.on_plane(pixel, z)
        b = self.on_plane(pixel + 10.0 * np.asarray(direction, float), z)
        return float(np.arctan2(b[1] - a[1], b[0] - a[0]))

    def height_at(self, pixel, depth):
        """z in base of the surface the depth image shows at `pixel`.

        `depth` is the distance along the optical axis, as RGB-D cameras report it."""
        ray = np.linalg.solve(self.K, [pixel[0], pixel[1], 1.0]) * depth
        return float((self.base_T_camera[:3, :3] @ ray + self.base_T_camera[:3, 3])[2])
