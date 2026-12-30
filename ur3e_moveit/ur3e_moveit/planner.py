"""Asks MoveIt for transit moves around obstacles.

plan_pick_place() plans the whole cycle first, without knowing about obstacles. replan() then
goes through its segments:

  joint      replaced by a path from MoveIt between the same two joint positions
  cartesian  kept, because a line near the tool has to stay a line; every point is checked

MoveIt gets the start state of each segment, with or without the tool in the hand. So all moves
are planned before the arm starts, and nothing is sent if one of them fails.
"""

import numpy as np
from geometry_msgs.msg import Pose, Vector3
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints,
                             JointConstraint, MoveItErrorCodes, PlanningScene, RobotState,
                             WorkspaceParameters)
from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan, GetStateValidity
from shape_msgs.msg import SolidPrimitive
from ur3e_kinematics.kinematics import JOINT_NAMES
from ur3e_pick_place.planner import PlanError, Segment

from .scene import fixed_boxes, in_hand, load_scene, low_zones

GROUP = 'ur_manipulator'
FINGERS = ['robotiq_hande_left_finger_joint', 'robotiq_hande_right_finger_joint']
HAND_LINKS = ['tool0', 'robotiq_hande_coupler', 'robotiq_hande_link',
              'robotiq_hande_left_finger', 'robotiq_hande_right_finger']
WORKSPACE = WorkspaceParameters(min_corner=Vector3(x=-1.0, y=-1.0, z=0.0),
                                max_corner=Vector3(x=1.0, y=1.0, z=2.0))
WORKSPACE.header.frame_id = 'world'
OPEN = 0.025            # fingers count as open all the time, they need the most space then


def to_pose(T):
    """4x4 matrix -> Pose."""
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in T[:3, 3])
    R = T[:3, :3]
    # Eigenvector of the largest eigenvalue of this symmetric matrix is the quaternion x, y, z, w.
    K = np.array([
        [R[0, 0] - R[1, 1] - R[2, 2], R[1, 0] + R[0, 1], R[2, 0] + R[0, 2], R[2, 1] - R[1, 2]],
        [R[1, 0] + R[0, 1], R[1, 1] - R[0, 0] - R[2, 2], R[2, 1] + R[1, 2], R[0, 2] - R[2, 0]],
        [R[2, 0] + R[0, 2], R[2, 1] + R[1, 2], R[2, 2] - R[0, 0] - R[1, 1], R[1, 0] - R[0, 1]],
        [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1], np.trace(R)]])
    q = np.linalg.eigh(K)[1][:, -1]
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = (
        float(v) for v in q)
    return pose


def box_object(name, size, T, frame):
    box = CollisionObject(id=name, operation=CollisionObject.ADD, pose=to_pose(T))
    box.header.frame_id = frame
    box.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(s) for s in size])]
    box.primitive_poses = [to_pose(np.eye(4))]
    return box


def robot_state(q, held=None):
    """State with joint angles q. held = (size, pose in tool0) of the tool in the hand."""
    state = RobotState()
    state.joint_state.name = JOINT_NAMES + FINGERS
    state.joint_state.position = [float(v) for v in q] + [OPEN, OPEN]
    if held:
        state.attached_collision_objects = [AttachedCollisionObject(
            link_name='tool0', object=box_object('held_tool', *held, 'tool0'),
            touch_links=HAND_LINKS)]
    return state


def dense(q, max_step=np.radians(2.0)):
    """Joint positions q with points in between, so that no joint moves more than max_step."""
    points = [q[:1]]
    for a, b in zip(q, q[1:]):
        n = max(1, int(np.ceil(np.abs(b - a).max() / max_step)))
        points.append(a + np.linspace(0.0, 1.0, n + 1)[1:, None] * (b - a))
    return np.concatenate(points)


class MoveItPlanner:
    """wait(future, timeout) blocks until a service has answered, while the node is spinning."""

    def __init__(self, node, wait, scene=None):
        self.wait = wait
        self.scene = scene or load_scene()
        self.log = node.get_logger()
        self.apply = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.plan = node.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.validity = node.create_client(GetStateValidity, '/check_state_validity')

    def connect(self, timeout=60.0):
        for client in (self.apply, self.plan, self.validity):
            if not client.wait_for_service(timeout):
                raise RuntimeError(f'{client.srv_name} not available, is move_group running?')
        self.show(fixed_boxes(self.scene))

    def show(self, boxes, operation=CollisionObject.ADD):
        """Adds boxes {name: (center, size)} to the planning scene, or removes them."""
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        for name, (center, size) in boxes.items():
            T = np.eye(4)
            T[:3, 3] = center
            box = box_object(name, size, T, 'base')
            box.operation = operation
            scene.world.collision_objects.append(box)
        reply = self.wait(self.apply.call_async(ApplyPlanningScene.Request(scene=scene)), 10.0)
        if not reply.success:
            raise RuntimeError('MoveIt did not accept the planning scene')

    def contacts(self, q, held=None):
        """Pairs of bodies that touch at joint angles q, as text. Empty if there are none."""
        request = GetStateValidity.Request(robot_state=robot_state(q, held), group_name='')
        reply = self.wait(self.validity.call_async(request), 10.0)
        pairs = {' and '.join(sorted((c.contact_body_1, c.contact_body_2)))
                 for c in reply.contacts}
        return pairs or (set() if reply.valid else {'unknown'})

    def check(self, segment, held=None):
        """Raises PlanError if the arm touches something on the way, looked at every 2 degrees."""
        for q in dense(segment.q):
            pairs = self.contacts(q, held)
            if pairs:
                raise PlanError(f'{segment.name}: contact between {", ".join(sorted(pairs))}')

    def transit(self, name, q0, q1, held=None):
        """Path from q0 to q1 that touches nothing, timed by MoveIt."""
        for left in reversed(range(self.scene['planning']['requests'])):
            try:
                path = self.search(name, q0, q1, held)
                self.check(path, held)
                return path
            except PlanError as error:
                if not left:
                    raise
                self.log.info(f'{error}, searching again')

    def search(self, name, q0, q1, held):
        options = self.scene['planning']
        request = GetMotionPlan.Request()
        r = request.motion_plan_request
        r.group_name = GROUP
        r.pipeline_id = 'ompl'
        r.workspace_parameters = WORKSPACE
        r.planner_id = options['planner']
        r.num_planning_attempts = options['attempts']
        r.allowed_planning_time = options['time']
        r.max_velocity_scaling_factor = options['velocity_scaling']
        r.max_acceleration_scaling_factor = options['acceleration_scaling']
        r.start_state = robot_state(q0, held)
        r.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=joint, position=float(angle), tolerance_above=1e-4,
                            tolerance_below=1e-4, weight=1.0)
            for joint, angle in zip(JOINT_NAMES, q1)])]
        reply = self.wait(self.plan.call_async(request), 30.0).motion_plan_response
        if reply.error_code.val != MoveItErrorCodes.SUCCESS:
            raise PlanError(f'{name}: MoveIt found no path (code {reply.error_code.val})')
        path = reply.trajectory.joint_trajectory
        order = [path.joint_names.index(joint) for joint in JOINT_NAMES]
        t = np.array([p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
                      for p in path.points])
        q = np.array([p.positions for p in path.points])[:, order]
        qd = np.array([p.velocities for p in path.points])[:, order]
        if max(np.abs(q[0] - q0).max(), np.abs(q[-1] - q1).max()) > 1e-3:
            raise PlanError(f'{name}: the path of MoveIt does not start or end where it should')
        q[0], q[-1], qd[0], qd[-1] = q0, q1, 0.0, 0.0
        return Segment(name, 'joint', t, q, qd)

    def replan(self, segments, held=None):
        """Segments that touch nothing. held = (size, pose in base) of the tool before it is
        picked up. Raises PlanError if MoveIt finds no way."""
        result, grasped = [], None
        zones = low_zones(self.scene)
        in_hand_at = []                  # what the hand holds during each segment
        for segment in segments:
            in_hand_at.append(grasped)
            if segment.gripper_after == 'close' and held:
                grasped = (held[0], in_hand(held[1], segment.q[-1]))
            elif segment.gripper_after == 'open':
                grasped = None

        self.show(zones)
        try:
            for segment, load in zip(segments, in_hand_at):
                if segment.kind == 'joint' and np.abs(segment.q[-1] - segment.q[0]).max() > 1e-3:
                    path = self.transit(segment.name, segment.q[0], segment.q[-1], load)
                    path.goal, path.gripper_after = segment.goal, segment.gripper_after
                    result.append(path)
                else:
                    result.append(segment)
        finally:
            self.show(zones, CollisionObject.REMOVE)
        for segment, load in zip(segments, in_hand_at):
            if segment.kind == 'cartesian':
                self.check(segment, load)
        return result
