"""Finds the tools on the table and puts each one in its own slot (ROS 2 node).

At HOME, where the arm does not block the view, the camera image is searched for tools.
One tool is picked and placed with the planner of ur3e_pick_place, then the node looks
again, until nothing is left in the pick area.

    ros2 run ur3e_vision sort_tools --ros-args -p use_sim_time:=true

Parameters: vision_config ('' = config/vision.yaml), max_tools, and those of pick_place.
Every search is published on /tool_detections/image.
"""

import copy
import threading
import time

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from ur3e_kinematics.kinematics import HOME
from ur3e_pick_place.pick_place_node import PickPlace
from ur3e_pick_place.planner import PlanError, joint_segment

from .camera import Camera
from .detector import ToolDetector, draw
from .settings import load_settings
from .targets import Target, to_target


class SortTools(PickPlace):
    """Uses the arm, gripper and logging of PickPlace; adds the camera and the loop."""

    def __init__(self):
        super().__init__('sort_tools', gripper='hande')
        self.declare_parameter('vision_config', '')
        self.declare_parameter('max_tools', 10)
        self.settings = load_settings(self.get_parameter('vision_config').value or None)
        self.camera = Camera.load(self.settings['camera_file'])
        self.detector = ToolDetector(self.settings['model_file'], self.settings['crop'],
                                     self.settings['threshold'])
        self.bridge = CvBridge()
        self.frames = {}
        # Reliable: an image is split into many packets, and one lost packet loses all of it.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, '/camera/color/image_raw',
                                 lambda m: self.on_frame('color', m), qos)
        self.create_subscription(Image, '/camera/depth/image_raw',
                                 lambda m: self.on_frame('depth', m), qos)
        self.debug = self.create_publisher(Image, '/tool_detections/image', 1)

    def on_frame(self, kind, msg):
        self.frames[kind] = msg

    def new_frames(self, timeout=10.0):
        """A colour and a depth image taken after this call."""
        asked = self.now()
        start = time.monotonic()
        while self.now() - asked < timeout and time.monotonic() - start < 10 * timeout:
            frames = dict(self.frames)
            if len(frames) == 2 and all(
                    m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 > asked
                    for m in frames.values()):
                return (self.bridge.imgmsg_to_cv2(frames['color'], 'bgr8'),
                        self.bridge.imgmsg_to_cv2(frames['depth']))
            time.sleep(0.02)
        raise TimeoutError('no camera images')

    def look(self):
        """Tools in the pick area, best score first."""
        color, depth = self.new_frames()
        detections = self.detector(color)
        self.debug.publish(self.bridge.cv2_to_imgmsg(draw(color, detections), 'bgr8'))
        targets = []
        for d in detections:
            result = to_target(d, depth, self.camera, self.settings)
            if isinstance(result, Target):
                targets.append(result)
                self.event(f'found {d.name} at x {result.x:.4f}, y {result.y:.4f}, '
                           f'heading {result.yaw:.1f} deg, score {d.score:.2f}')
            else:
                self.get_logger().debug(f'ignored {d.name}: {result}')
        return targets

    def task_for(self, target):
        cfg = copy.deepcopy(self.cfg)
        cfg['table_z'] = self.settings['table_z']
        cfg['instrument'] = {'x': target.x, 'y': target.y, 'yaw': target.yaw}
        cfg['place'] = self.settings['slots'][target.name]
        cfg['grasp_height'] = self.settings['grasp_height']
        cfg['release_height'] = cfg['grasp_height'] + 0.001     # no tray here
        cfg['keep_direction'] = True
        return cfg

    def plan_home(self, q):
        return joint_segment('to_home', q, HOME, self.cfg['durations']['home'],
                             self.cfg['points']['joint'], self.cfg['max_joint_step_deg'])

    def go_home(self):
        q = self.q_meas.copy()
        if np.abs(q - HOME).max() > 0.01:
            self.execute(self.plan_home(q))

    def pick_and_place(self, target):
        """True if the tool was put down; False if the gripper closed on nothing."""
        segments = self.plan(self.task_for(target), self.q_meas.copy())
        self.grip('open')
        for segment in segments:
            self.execute(segment)
            if segment.gripper_after:
                self.grip(segment.gripper_after)
                if segment.gripper_after == 'close' and not self.gripper.holding_something():
                    self.event(f'missed the {target.name}')
                    self.grip('open')
                    lift = next(s for s in segments if s.name == 'lift')
                    self.execute(lift)
                    self.go_home()
                    return False
        self.event(f'{target.name} placed')
        return True

    def run(self):
        self.wait_until_ready()
        self.go_home()
        placed, failures = [], {}
        for _ in range(self.get_parameter('max_tools').value * self.settings['max_attempts']):
            targets = [t for t in self.look()
                       if failures.get(t.name, 0) < self.settings['max_attempts']]
            occupied = [t for t in targets if t.name in placed]
            for t in occupied:
                self.get_logger().warning(f'the slot for {t.name} is taken, leaving this one')
            targets = [t for t in targets if t.name not in placed]
            if not targets or len(placed) >= self.get_parameter('max_tools').value:
                break
            target = targets[0]
            try:
                done = self.pick_and_place(target)
            except PlanError as error:
                self.event(f'no safe motion for the {target.name}: {error}')
                failures[target.name] = self.settings['max_attempts']
                continue
            if done:
                placed.append(target.name)
            else:
                failures[target.name] = failures.get(target.name, 0) + 1
        self.event(f'sorted {len(placed)} tools: {", ".join(placed) or "none"}')
        left = [n for n, count in failures.items() if n not in placed]
        if left:
            raise RuntimeError(f'could not sort: {", ".join(left)}')


def main(node_type=SortTools):
    rclpy.init()
    node = node_type()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    ok = False
    try:
        node.run()
        ok = True
    except (PlanError, RuntimeError, TimeoutError) as error:
        node.get_logger().error(f'stopped: {error}')
    except KeyboardInterrupt:
        pass
    finally:
        node.save_log()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
