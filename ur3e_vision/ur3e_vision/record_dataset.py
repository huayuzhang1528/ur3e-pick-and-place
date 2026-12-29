"""Records labelled images in Gazebo: random tools on the table, exact labels from their poses.

    ros2 launch ur3e_vision_sim sim.launch.py world:=dataset gui:=false
    ros2 run ros_gz_bridge parameter_bridge \
        /world/dataset/set_pose@ros_gz_interfaces/srv/SetEntityPose
    ros2 run ur3e_vision record_dataset --out ~/tools_dataset --count 1500

Writes images/00000.jpg (the crop the network sees) and labels.json with one list per
image: [class, u, v, du, dv], in crop pixels.
"""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import Image

from .camera import Camera
from .settings import load_settings
from .tools import TOOLS, grasp_of

COPIES = 2                                  # of every tool in the dataset world
AREA = (-0.33, 0.25, 0.15, 0.50)            # x min, x max, y min, y max in the world frame
WORLD_T_BASE = np.diag([-1.0, -1.0, 1.0])   # the UR `base` frame is turned by 180 degrees


def rectangle(tool, x, y, yaw, margin=0.012):
    size = (tool.size[0] + margin, tool.size[1] + margin)
    return ((x * 1000, y * 1000), (size[0] * 1000, size[1] * 1000), np.degrees(yaw))


def random_layout(rng):
    """{model name: (tool, x, y, yaw)} for 0 to 7 tools that do not touch."""
    pool = [(f'{t.name}_{i}', t) for t in TOOLS for i in range(COPIES)]
    layout, taken = {}, []
    for k in rng.permutation(len(pool))[:rng.integers(0, 8)]:
        name, tool = pool[k]
        for _ in range(30):
            x, y = rng.uniform(AREA[0], AREA[1]), rng.uniform(AREA[2], AREA[3])
            yaw = rng.uniform(-np.pi, np.pi)
            r = rectangle(tool, x, y, yaw)
            if all(cv2.rotatedRectangleIntersection(r, o)[0] == cv2.INTERSECT_NONE for o in taken):
                layout[name] = (tool, x, y, yaw)
                taken.append(r)
                break
    return layout


def labels(layout, camera, crop, table_z):
    """Network targets for one layout. Tools whose grasp point is outside the crop are left out."""
    out = []
    for tool, x, y, yaw in layout.values():
        point, heading = grasp_of(tool, x, y, yaw)
        tip = point + 0.05 * np.array([np.cos(heading), np.sin(heading)])
        z = table_z + tool.height / 2
        in_base = np.array([[*point, z], [*tip, z]]) @ WORLD_T_BASE
        (u, v), end = camera.project(in_base) - crop[:2]
        if 0 <= u < crop[2] and 0 <= v < crop[3]:
            d = (end - (u, v)) / np.linalg.norm(end - (u, v))
            out.append([TOOLS.index(tool), *(round(float(q), 3) for q in (u, v, *d))])
    return out


class Recorder:
    def __init__(self, table_top):
        self.node = rclpy.create_node('record_dataset')
        self.table_top = table_top
        self.client = self.node.create_client(SetEntityPose, '/world/dataset/set_pose')
        self.image, self.placed = None, {}
        self.node.create_subscription(Image, '/camera/color/image_raw', self.on_image,
                                      qos_profile_sensor_data)
        if not self.client.wait_for_service(30.0):
            raise SystemExit('no /world/dataset/set_pose service, see the usage above')

    def on_image(self, msg):
        self.image = msg

    def move(self, layout):
        wanted = {name: (x, y, yaw, self.table_top + tool.height / 2)
                  for name, (tool, x, y, yaw) in layout.items()}
        for name in self.placed:
            wanted.setdefault(name, (3.0, 0.0, 0.0, 0.1))        # out of sight
        futures = []
        for name, (x, y, yaw, z) in wanted.items():
            request = SetEntityPose.Request(entity=Entity(name=name, type=Entity.MODEL))
            p = request.pose
            p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
            p.orientation.z, p.orientation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2))
            futures.append(self.client.call_async(request))
        for f in futures:
            rclpy.spin_until_future_complete(self.node, f, timeout_sec=5.0)
            if not f.done() or not f.result().success:
                raise RuntimeError('Gazebo did not move a tool')
        self.placed = layout

    def next_images(self, count):
        """The image after `count` new ones, so that it shows the new layout."""
        for _ in range(count):
            self.image = None
            while self.image is None:
                rclpy.spin_once(self.node, timeout_sec=1.0)
        return CvBridge().imgmsg_to_cv2(self.image, 'bgr8')


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--count', type=int, default=1500)
    parser.add_argument('--seed', type=int, default=0)
    args = parser.parse_args()
    settings = load_settings()
    camera, crop = Camera.load(settings['camera_file']), settings['crop']
    (args.out / 'images').mkdir(parents=True, exist_ok=True)

    rclpy.init()
    recorder = Recorder(settings['world_table_top'])
    rng = np.random.default_rng(args.seed)
    everything = {}
    for k in range(args.count):
        layout = random_layout(rng)
        recorder.move(layout)
        image = recorder.next_images(3)
        u, v, w, h = crop
        name = f'{k:05d}.jpg'
        cv2.imwrite(str(args.out / 'images' / name), image[v:v + h, u:u + w],
                    [cv2.IMWRITE_JPEG_QUALITY, 95])
        everything[name] = labels(layout, camera, crop, settings['table_z'])
        if k % 100 == 99:
            print(f'{k + 1} images', flush=True)
    (args.out / 'labels.json').write_text(json.dumps(everything))
    rclpy.shutdown()


if __name__ == '__main__':
    main()
