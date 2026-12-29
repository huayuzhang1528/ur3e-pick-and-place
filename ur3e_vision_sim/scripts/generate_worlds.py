#!/usr/bin/env python3
"""Writes worlds/tools.sdf, worlds/dataset.sdf and worlds/calibration.sdf.

The three worlds share the table, the light and the camera; only what lies on the table
differs. The launch file adds the robot. The calibration board is drawn here too.
"""

from pathlib import Path

import cv2

WORLDS = Path(__file__).resolve().parents[1] / 'worlds'

TABLE_TOP = 0.773
CAMERA_POSE = (0.0, 0.3224, 2.114, 0.0, 1.5708, 1.5708)

SYSTEMS = [
    ('gz-sim-physics-system', 'gz::sim::systems::Physics', ''),
    ('gz-sim-user-commands-system', 'gz::sim::systems::UserCommands', ''),
    ('gz-sim-scene-broadcaster-system', 'gz::sim::systems::SceneBroadcaster', ''),
    ('gz-sim-sensors-system', 'gz::sim::systems::Sensors',
     '<render_engine>ogre2</render_engine>'),
]

# Boards of the table: x, y, size x, size y. They leave a gap for the robot base.
BOARDS = [(0.0, 0.4085, 1.121, 0.617), (-0.3303, 0.0055, 0.4605, 0.189),
          (0.3303, 0.0055, 0.4605, 0.189)]


def box(name, pose, size, material, friction=0.3):
    geometry = f'<geometry><box><size>{size}</size></box></geometry>'
    return f'''
        <collision name="{name}_collision"><pose>{pose}</pose>{geometry}
          <surface><friction><ode><mu>{friction}</mu><mu2>{friction}</mu2></ode></friction></surface>
        </collision>
        <visual name="{name}_visual"><pose>{pose}</pose>{geometry}
          {material}
        </visual>'''


def colour(r, g, b):
    return (f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>'
            '<specular>0.1 0.1 0.1 1</specular></material>')


PLYWOOD = ('<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>'
           '<specular>0.1 0.1 0.1 1</specular><pbr><metal>'
           '<albedo_map>model://table/materials/plywood.jpg</albedo_map>'
           '<roughness>0.8</roughness><metalness>0.0</metalness></metal></pbr></material>')


def table():
    parts = ''.join(box(f'board{i}', f'{x} {y} {TABLE_TOP - 0.009} 0 0 0', f'{sx} {sy} 0.018',
                        PLYWOOD) for i, (x, y, sx, sy) in enumerate(BOARDS))
    parts += box('stand', '0 0.314 0.3725 0 0 0', '1.10 0.79 0.745', colour(0.07, 0.25, 0.45))
    parts += box('mount', '0 0 0.755 0 0 0', '0.178 0.178 0.02', colour(0.07, 0.25, 0.45))
    return f'''
    <model name="table">
      <static>true</static>
      <link name="link">{parts}
      </link>
    </model>'''


def camera(rate, depth):
    pose = ' '.join(str(v) for v in CAMERA_POSE)
    return f'''
    <model name="camera">
      <static>true</static>
      <pose>{pose}</pose>
      <link name="camera_link">
        <visual name="visual">
          <pose>-0.02 0 0 0 0 0</pose>
          <geometry><box><size>0.025 0.09 0.025</size></box></geometry>
          {colour(0.05, 0.05, 0.05)}
        </visual>
        <sensor name="rgbd" type="{'rgbd_camera' if depth else 'camera'}">
          <topic>{'camera' if depth else 'camera/image'}</topic>
          <update_rate>{rate}</update_rate>
          <always_on>true</always_on>
          <gz_frame_id>camera_optical_frame</gz_frame_id>
          <camera>
            <horizontal_fov>1.047</horizontal_fov>
            <image><width>1280</width><height>720</height></image>
            <clip><near>0.1</near><far>10</far></clip>
          </camera>
        </sensor>
      </link>
    </model>'''


def world(name, content, rate, depth):
    plugins = ''.join(f'\n    <plugin filename="{f}" name="{n}">{c}</plugin>' for f, n, c in SYSTEMS)
    return f'''<?xml version="1.0"?>
<!-- Written by scripts/generate_worlds.py. -->
<sdf version="1.9">
  <world name="{name}">
    <physics name="2ms" type="ode">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>{plugins}
    <scene>
      <ambient>0.45 0.45 0.45 1</ambient>
      <background>0.7 0.7 0.7 1</background>
      <shadows>true</shadows>
    </scene>
    <light name="sun" type="directional">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.7 0.7 0.7 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
    </light>
    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal></plane></geometry></collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>
          {colour(0.45, 0.45, 0.47)}
        </visual>
      </link>
    </model>{table()}{camera(rate, depth)}{content}
  </world>
</sdf>
'''


def tool(model, name, x, y, yaw, half_height, static=False):
    z = TABLE_TOP + half_height + (0 if static else 0.002)
    return f'''
    <include>
      <uri>model://{model}</uri>
      <name>{name}</name>
      <static>{str(static).lower()}</static>
      <pose>{x} {y} {z:.4f} 0 0 {yaw}</pose>
    </include>'''


BOARD_SIZE = (0.40, 0.25)       # 8 x 5 squares of 50 mm, see ur3e_vision/calibrate.py
BOARD_THICKNESS = 0.002


def write_board_picture(path):
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    board = cv2.aruco.CharucoBoard((8, 5), 0.050, 0.037, dictionary)
    path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(path), board.generateImage((1600, 1000)))


def calibration_board(x, y):
    material = ('<material><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular><pbr><metal>'
                '<albedo_map>model://table/materials/charuco.png</albedo_map>'
                '<roughness>1.0</roughness><metalness>0.0</metalness></metal></pbr></material>')
    return f'''
    <model name="calibration_board">
      <static>true</static>
      <pose>{x} {y} {TABLE_TOP + BOARD_THICKNESS} 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>{BOARD_SIZE[0]} {BOARD_SIZE[1]}</size></plane></geometry>
          {material}
        </visual>
      </link>
    </model>'''


HALF_HEIGHT = {'hemostat': 0.0043, 'scissors': 0.0035, 'forceps': 0.0045,
               'scalpel': 0.00325, 'needle_holder': 0.0040}

if __name__ == '__main__':
    WORLDS.mkdir(exist_ok=True)
    write_board_picture(WORLDS.parent / 'models/table/materials/charuco.png')
    start = [('hemostat', -0.21, 0.30, 0.6), ('scissors', -0.09, 0.34, 2.4),
             ('forceps', 0.10, 0.25, -0.8), ('scalpel', 0.01, 0.28, 1.2),
             ('needle_holder', 0.13, 0.36, -1.9)]
    tools = ''.join(tool(m, m, x, y, yaw, HALF_HEIGHT[m]) for m, x, y, yaw in start)
    # two of each, moved to random places by the dataset recorder
    pool = ''.join(tool(m, f'{m}_{i}', -0.45 + 0.15 * i, 2 + 0.3 * k, 0, h, static=True)
                   for k, (m, h) in enumerate(HALF_HEIGHT.items()) for i in range(2))
    for name, content, rate, depth in [('tools', tools, 5, True), ('dataset', pool, 15, False),
                                ('calibration', calibration_board(0.0, 0.36), 5, True)]:
        (WORLDS / f'{name}.sdf').write_text(world(name, content, rate, depth), newline='\n')
        print('wrote', name)
