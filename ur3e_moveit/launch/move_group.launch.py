"""Starts the MoveIt planning server for the UR3e with the Hand-E. It only plans; the trajectories
are sent to the arm by the node that asked for them.

    ros2 launch ur3e_moveit move_group.launch.py [use_sim_time:=true]
"""

import re

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def load(package, name):
    with open(f'{get_package_share_directory(package)}/config/{name}') as f:
        return yaml.safe_load(f)


def robot_description(path):
    """URDF in which wrist 3 has the limits of ur3e_kinematics, two full turns. ur_description
    lets it turn forever. MoveIt then takes 350 and -10 degrees for the same position, and a move
    could end one turn away from where the next one starts."""
    urdf = xacro.process_file(path).toxml()
    urdf, count = re.subn(r'(<joint name="wrist_3_joint" type=)"continuous"(.*?<limit )',
                          r'\1"revolute"\2lower="-6.283185307" upper="6.283185307" ',
                          urdf, count=1, flags=re.S)
    if not count and 'name="wrist_3_joint" type="revolute"' not in urdf:
        raise RuntimeError('wrist_3_joint not found in the robot description')
    return urdf


def generate_launch_description():
    config = f'{get_package_share_directory("ur3e_moveit")}/config'
    sim = get_package_share_directory('ur3e_vision_sim')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             parameters=[{
                 'robot_description': robot_description(f'{sim}/urdf/ur3e_vision.urdf.xacro'),
                 'robot_description_semantic': xacro.process_file(
                     f'{config}/ur3e_hande.srdf.xacro').toxml(),
                 'robot_description_kinematics': load('ur_moveit_config', 'kinematics.yaml'),
                 'robot_description_planning': load('ur_moveit_config', 'joint_limits.yaml'),
                 'planning_pipelines': ['ompl'],
                 'default_planning_pipeline': 'ompl',
                 'ompl': load('ur3e_moveit', 'ompl_planning.yaml'),
                 'allow_trajectory_execution': False,
                 'use_sim_time': LaunchConfiguration('use_sim_time'),
             }]),
    ])
