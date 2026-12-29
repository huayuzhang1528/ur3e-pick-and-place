#!/usr/bin/env python3
"""One GripperCommand action for the simulated Robotiq Hand-E.

The two Hand-E fingers are driven by two effort-controlled GripperActionControllers,
hande_left_controller and hande_right_controller (one per finger, because ign_ros2_control
on Humble does not pass effort commands to a mimic joint). This node offers the single
action that ur3e_pick_place uses,

    /gripper_controller/gripper_cmd   control_msgs/action/GripperCommand
    position 0.025 = open (50 mm gap), 0.0 = closed, max_effort = force per finger [N]

and forwards every goal to both finger controllers. The result reports the left finger;
reached_goal only if both fingers reached the goal, stalled if either stopped on an object.

The two goals never arrive at exactly the same time. When the hand opens, the finger that is
still closing would push the object after the one that is already moving away. With the
parameter relax_before_opening both fingers first get the position where they are as their
goal, so neither pushes any more, and only then the goal to open.
"""

import time

import rclpy
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

FINGERS = ('/hande_left_controller/gripper_cmd', '/hande_right_controller/gripper_cmd')


class HandEGripperServer(Node):
    def __init__(self):
        super().__init__('hande_gripper_server')
        self.declare_parameter('timeout', 10.0)
        self.declare_parameter('relax_before_opening', False)
        self.gripped = None         # finger position [m] while something is held
        group = ReentrantCallbackGroup()
        self.fingers = [ActionClient(self, GripperCommand, name, callback_group=group)
                        for name in FINGERS]
        self.server = ActionServer(self, GripperCommand, '/gripper_controller/gripper_cmd',
                                   self.execute, callback_group=group,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT)

    def wait(self, future, timeout):
        t0 = time.monotonic()
        while not future.done():
            if time.monotonic() - t0 > timeout:
                return None
            time.sleep(0.005)
        return future.result()

    def move(self, position, max_effort, timeout):
        """Both fingers to a position. Their two results, or a text that says what failed."""
        goal = GripperCommand.Goal()
        goal.command.position, goal.command.max_effort = position, max_effort
        handles = [self.wait(c.send_goal_async(goal), timeout) for c in self.fingers]
        if any(h is None or not h.accepted for h in handles):
            return 'a finger controller rejected the goal'
        results = [self.wait(h.get_result_async(), timeout) for h in handles]
        if any(r is None for r in results):
            return 'a finger controller timed out'
        return [r.result for r in results]

    def execute(self, goal_handle):
        timeout = self.get_parameter('timeout').value
        command = goal_handle.request.command
        result = GripperCommand.Result()
        for client in self.fingers:
            if not client.wait_for_server(timeout_sec=timeout):
                self.get_logger().error(f'{client._action_name} not available')
                goal_handle.abort()
                return result
        if (self.get_parameter('relax_before_opening').value and self.gripped is not None
                and command.position > self.gripped):
            self.move(self.gripped, command.max_effort, timeout)
            time.sleep(0.3)
        results = self.move(command.position, command.max_effort, timeout)
        if isinstance(results, str):
            self.get_logger().error(results)
            goal_handle.abort()
            return result
        left, right = results
        self.gripped = ((left.position + right.position) / 2 if left.stalled and right.stalled
                        else None)
        result.position = left.position
        result.effort = left.effort
        result.stalled = left.stalled or right.stalled
        result.reached_goal = left.reached_goal and right.reached_goal
        self.get_logger().info(
            f'goal {command.position * 1000:.1f} mm: fingers at {left.position * 1000:.1f} / '
            f'{right.position * 1000:.1f} mm, reached={result.reached_goal}, stalled={result.stalled}')
        goal_handle.succeed()
        return result


def main():
    rclpy.init()
    node = HandEGripperServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
