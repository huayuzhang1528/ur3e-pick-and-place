"""Starts the Gazebo cell and sorts the tools on the table.

    ros2 launch ur3e_vision sort.launch.py [gui:=false]
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim = get_package_share_directory('ur3e_vision_sim')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='show the Gazebo window'),
        DeclareLaunchArgument('world', default_value='tools'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(f'{sim}/launch/sim.launch.py'),
            launch_arguments={'gui': LaunchConfiguration('gui'),
                              'world': LaunchConfiguration('world')}.items()),
        Node(package='ur3e_vision', executable='sort_tools', output='screen',
             parameters=[{'use_sim_time': True,
                          'controller_action':
                              '/joint_trajectory_controller/follow_joint_trajectory'}]),
    ])
