#!/usr/bin/env python3
"""Builds the scissors, forceps, scalpel and needle holder models and the table texture.

Every tool model uses the frame of the hemostat model: the origin is the centre of the
tool, the long axis is y, the tip points to -y and the thickness is along z. Dimensions
are in metres.

    python3 generate_tools.py      (needs numpy, shapely, trimesh, mapbox_earcut, opencv)
"""

from pathlib import Path

import cv2
import numpy as np
import trimesh
from shapely.affinity import rotate, scale, translate
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union

MODELS = Path(__file__).resolve().parents[1] / 'models'

SDF = '''<?xml version="1.0"?>
<!-- Written by scripts/generate_tools.py. -->
<sdf version="1.9">
  <model name="{name}">
    <link name="link">
      <inertial>
        <mass>{mass}</mass>
        <inertia>
          <ixx>{ixx:.3e}</ixx><iyy>{iyy:.3e}</iyy><izz>{izz:.3e}</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>
      <visual name="visual">
        <geometry><mesh><uri>model://{name}/meshes/{name}.stl</uri></mesh></geometry>
        <material>
          <ambient>0.6 0.6 0.63 1</ambient>
          <diffuse>0.72 0.72 0.75 1</diffuse>
          <specular>0.9 0.9 0.9 1</specular>
        </material>
      </visual>
{collisions}
    </link>
  </model>
</sdf>
'''

COLLISION = '''      <collision name="{name}">
        <pose>{x:.5f} {y:.5f} 0 0 0 {yaw:.4f}</pose>
        <geometry><box><size>{w:.5f} {l:.5f} {t:.5f}</size></box></geometry>
        <surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction></surface>
      </collision>'''

CONFIG = '''<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>Surgical {title}, long axis along y, tip towards -y.</description>
</model>
'''


def write_model(name, outline, thickness, mass, extras=(), boxes=()):
    """outline: 2D shape extruded to `thickness`. extras: (shape, height) laid on top."""
    parts = [trimesh.creation.extrude_polygon(outline, thickness)]
    for shape, height in extras:
        part = trimesh.creation.extrude_polygon(shape, height)
        part.apply_translation([0, 0, thickness])
        parts.append(part)
    mesh = trimesh.util.concatenate(parts)
    mesh.apply_translation([0, 0, -thickness / 2])
    folder = MODELS / name
    (folder / 'meshes').mkdir(parents=True, exist_ok=True)
    mesh.export(folder / 'meshes' / f'{name}.stl')

    x0, y0, x1, y1 = outline.bounds
    w, length = x1 - x0, y1 - y0
    text = SDF.format(
        name=name, mass=mass,
        ixx=mass * (length**2 + thickness**2) / 12, iyy=mass * (w**2 + thickness**2) / 12,
        izz=mass * (w**2 + length**2) / 12,
        collisions='\n'.join(COLLISION.format(name=n, x=x, y=y, yaw=yaw, w=bw, l=bl, t=thickness)
                             for n, x, y, yaw, bw, bl in boxes))
    (folder / 'model.sdf').write_text(text, newline='\n')
    (folder / 'model.config').write_text(CONFIG.format(name=name, title=name.replace('_', ' ')), newline='\n')
    print(f'{name}: {w * 1000:.1f} x {length * 1000:.1f} x {thickness * 1000:.1f} mm, '
          f'{len(mesh.faces)} faces')


def scissors():
    pivot = (0.0, -0.018)
    half_open = 6.0      # degrees each blade is turned from the centre line
    blade = Polygon([(-0.0045, 0.004), (0.0045, 0.004), (0.0042, -0.020),
                     (0.0015, -0.050), (0.0, -0.053), (-0.0015, -0.050), (-0.0030, -0.020)])
    parts = [Point(pivot).buffer(0.0055)]
    for side in (-1, 1):
        b = blade if side > 0 else scale(blade, xfact=-1, origin=(0, 0))
        parts.append(translate(rotate(b, side * half_open, origin=(0, 0)), *pivot))
        ring_centre = (side * 0.0215, 0.052)
        ring = scale(Point(ring_centre).buffer(0.0125), yfact=1.35)
        hole = scale(Point(ring_centre).buffer(0.0090), yfact=1.45)
        shank = LineString([pivot, (side * 0.0045, 0.010), (side * 0.0135, 0.040)])
        parts += [ring.difference(hole), shank.buffer(0.0026).difference(hole)]
    outline = unary_union(parts)
    screw = Point(pivot).buffer(0.0032)
    write_model('scissors', outline, 0.007, 0.045, extras=[(screw, 0.0008)], boxes=[
        ('pivot', 0, -0.018, 0, 0.0110, 0.0240),
        ('blade_left', -0.0045, -0.0500, np.radians(-6), 0.0050, 0.0380),
        ('blade_right', 0.0045, -0.0500, np.radians(6), 0.0050, 0.0380),
        ('shank_left', -0.0065, 0.0150, np.radians(17), 0.0052, 0.0420),
        ('shank_right', 0.0065, 0.0150, np.radians(-17), 0.0052, 0.0420),
        ('ring_left', -0.0215, 0.0520, 0, 0.0250, 0.0338),
        ('ring_right', 0.0215, 0.0520, 0, 0.0250, 0.0338),
    ])


def forceps():
    y = np.linspace(0, 1, 40)
    parts = []
    for side in (-1, 1):
        # joined at the back (+y), widest in the middle, almost closed at the tip
        centre = 0.0018 + 0.0042 * np.sin(np.pi * np.clip(y * 1.05, 0, 1)) ** 0.9
        width = np.interp(y, [0, 0.45, 0.8, 1], [0.0022, 0.0020, 0.0013, 0.0007])
        ys = 0.065 - 0.130 * y
        outer, inner = side * (centre + width), side * np.maximum(centre - width, 0)
        parts.append(Polygon(np.r_[np.c_[outer, ys], np.c_[inner, ys][::-1]]).buffer(0))
    parts.append(Polygon([(-0.004, 0.065), (0.004, 0.065), (0.0045, 0.050), (-0.0045, 0.050)]))
    write_model('forceps', unary_union(parts), 0.009, 0.030, boxes=[
        ('back', 0, 0.0500, 0, 0.0085, 0.0300),
        ('middle', 0, 0.0100, 0, 0.0155, 0.0500),
        ('front', 0, -0.0400, 0, 0.0090, 0.0500),
    ])


def scalpel():
    handle = Polygon([(-0.0035, 0.070), (0.0035, 0.070), (0.0040, 0.060), (0.0040, 0.000),
                      (0.0055, -0.015), (0.0050, -0.028), (0.0030, -0.036), (-0.0030, -0.036),
                      (-0.0050, -0.028), (-0.0055, -0.015), (-0.0040, 0.000), (-0.0040, 0.060)])
    blade = Polygon([(-0.0030, -0.034), (0.0030, -0.034), (0.0034, -0.044), (0.0032, -0.058),
                     (0.0010, -0.067), (-0.0030, -0.070)])
    slot = LineString([(0, 0.030), (0, 0.055)]).buffer(0.0012)
    write_model('scalpel', unary_union([handle.difference(slot), blade]), 0.0065, 0.025, boxes=[
        ('handle', 0, 0.0350, 0, 0.0080, 0.0700),
        ('neck', 0, -0.0170, 0, 0.0106, 0.0340),
        ('blade', 0, -0.0520, 0, 0.0062, 0.0360),
    ])


def needle_holder():
    """Short, blunt jaws and long, almost parallel shanks with small rings."""
    pivot = (0.0, -0.040)
    jaws = Polygon([(-0.0058, -0.036), (0.0058, -0.036), (0.0050, -0.055), (0.0036, -0.075),
                    (-0.0036, -0.075), (-0.0050, -0.055)])
    parts = [Point(pivot).buffer(0.0068), jaws]
    for side in (-1, 1):
        ring_centre = (side * 0.0150, 0.0640)
        ring = Point(ring_centre).buffer(0.0110)
        hole = Point(ring_centre).buffer(0.0078)
        shank = LineString([pivot, (side * 0.0042, -0.020), (side * 0.0062, 0.030),
                            (side * 0.0110, 0.0560)])
        parts += [ring.difference(hole), shank.buffer(0.0026).difference(hole)]
    parts.append(LineString([(-0.0070, 0.036), (0.0070, 0.036)]).buffer(0.0018))   # ratchet
    screw = Point(pivot).buffer(0.0036)
    write_model('needle_holder', unary_union(parts), 0.008, 0.050, extras=[(screw, 0.0008)], boxes=[
        ('jaws', 0, -0.0560, 0, 0.0100, 0.0380),
        ('pivot', 0, -0.0400, 0, 0.0130, 0.0130),
        ('shank_left', -0.0060, 0.0100, np.radians(4), 0.0056, 0.0880),
        ('shank_right', 0.0060, 0.0100, np.radians(-4), 0.0056, 0.0880),
        ('ring_left', -0.0150, 0.0640, 0, 0.0220, 0.0220),
        ('ring_right', 0.0150, 0.0640, 0, 0.0220, 0.0220),
    ])


def table_texture():
    """Plywood: long stretched noise along the grain."""
    rng = np.random.default_rng(3)
    h, w = 1024, 1536
    grain = cv2.resize(rng.normal(size=(h // 2, 12)), (w, h), interpolation=cv2.INTER_CUBIC)
    fine = cv2.resize(rng.normal(size=(h, 60)), (w, h), interpolation=cv2.INTER_CUBIC)
    waves = cv2.resize(rng.normal(size=(8, 5)), (w, h), interpolation=cv2.INTER_CUBIC)
    v = 0.05 * grain + 0.03 * fine + 0.04 * waves
    base = np.array([110, 165, 205], float)       # BGR
    image = np.clip(base * (1 + v[..., None]), 0, 255).astype(np.uint8)
    folder = MODELS / 'table' / 'materials'
    folder.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(folder / 'plywood.jpg'), image, [cv2.IMWRITE_JPEG_QUALITY, 88])


if __name__ == '__main__':
    scissors()
    forceps()
    scalpel()
    needle_holder()
    table_texture()
