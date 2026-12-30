"""Starts the cell with the obstacles and sorts the tools around them.

    ros2 launch ur3e_moveit sort.launch.py [gui:=false]
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('ur3e_moveit')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='show the Gazebo window'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(f'{share}/launch/sim.launch.py'),
            launch_arguments={'gui': LaunchConfiguration('gui')}.items()),
        Node(package='ur3e_moveit', executable='sort_tools', output='screen',
             parameters=[{'use_sim_time': True,
                          'controller_action':
                              '/joint_trajectory_controller/follow_joint_trajectory'}]),
    ])
