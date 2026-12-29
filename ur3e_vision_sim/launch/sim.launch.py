"""Gazebo cell with the UR3e, the Hand-E, the tools and the overhead RGB-D camera.

    ros2 launch ur3e_vision_sim sim.launch.py [gui:=false] [world:=tools]

Arm:     /joint_trajectory_controller/follow_joint_trajectory
Gripper: /gripper_controller/gripper_cmd
Camera:  /camera/color/image_raw, /camera/depth/image_raw, /camera/color/camera_info
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def share(package):
    return get_package_share_directory(package)


def gazebo(context):
    world = LaunchConfiguration('world').perform(context)
    if not os.path.isabs(world):
        world = f'{share("ur3e_vision_sim")}/worlds/{world}.sdf'
    cmd = ['gz', 'sim', '-r', world]
    if LaunchConfiguration('gui').perform(context).lower() != 'true':
        cmd.append('-s')
        if not os.environ.get('DISPLAY'):
            cmd.append('--headless-rendering')
    return [ExecuteProcess(cmd=cmd, output='screen')]


def generate_launch_description():
    sim = share('ur3e_vision_sim')
    # model://hemostat, model://scissors and the package:// meshes of the gripper
    resources = os.pathsep.join([f'{sim}/models', f'{share("ur3e_hande_sim")}/models',
                                 str(Path(share('robotiq_hande_description')).parent)])
    description = ParameterValue(Command(['xacro ', f'{sim}/urdf/ur3e_vision.urdf.xacro']),
                                 value_type=str)
    sim_time = {'use_sim_time': True}
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'ur3e'])
    controllers = Node(package='controller_manager', executable='spawner', output='screen',
                       arguments=['joint_state_broadcaster', 'joint_trajectory_controller',
                                  'hande_left_controller', 'hande_right_controller',
                                  '--controller-manager-timeout', '60'])
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='show the Gazebo window'),
        DeclareLaunchArgument('world', default_value='tools',
                              description='name of a file in worlds/, or an absolute path'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resources),
        OpaqueFunction(function=gazebo),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}, sim_time]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': f'{sim}/config/bridge.yaml'}, sim_time]),
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[controllers])),
        Node(package='ur3e_hande_sim', executable='hande_gripper_server.py', output='screen',
             parameters=[sim_time, {'relax_before_opening': True}]),
    ])
