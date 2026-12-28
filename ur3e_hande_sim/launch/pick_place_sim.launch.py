"""Gazebo with the UR3e + Robotiq Hand-E on a lab table and the hemostat
(ROS 2 Humble, Gazebo Fortress).

Starts the base launch file enpm662_gazebo/enpm662_ur3e_cubes.launch.py with this
package's robot description (Hand-E instead of the suction cup), controllers and world,
then starts the two finger controllers and the gripper action server.

    ros2 launch ur3e_hande_sim pick_place_sim.launch.py

Arm:     /scaled_joint_trajectory_controller/follow_joint_trajectory
Gripper: /gripper_controller/gripper_cmd (control_msgs/action/GripperCommand),
         position 0.025 = open (50 mm), 0.0 = closed, max_effort = force per finger [N].
         Served by scripts/hande_gripper_server.py, which drives one effort controller
         per finger.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = PathJoinSubstitution(
        [FindPackageShare('ur3e_hande_sim'), 'worlds', 'pick_place_table.sdf'])
    base_launch = PathJoinSubstitution(
        [FindPackageShare('enpm662_gazebo'), 'launch', 'enpm662_ur3e_cubes.launch.py'])
    # The Hand-E meshes are package://robotiq_hande_description/...; Gazebo finds them through
    # the resource path, which must contain the folder that holds that package.
    hande_share_parent = os.path.dirname(get_package_share_directory('robotiq_hande_description'))

    return LaunchDescription([
        DeclareLaunchArgument('gazebo_gui', default_value='true', description='Start the Gazebo GUI?'),
        DeclareLaunchArgument('launch_rviz', default_value='false', description='Start RViz?'),
        AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', hande_share_parent),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', hande_share_parent),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(base_launch),
            # an absolute world path is used as is by the base launch file
            launch_arguments={
                'world_file': world,
                'description_package': 'ur3e_hande_sim',
                'description_file': 'ur3e_hande.urdf.xacro',
                'runtime_config_package': 'ur3e_hande_sim',
                'controllers_file': 'ur3e_hande_controllers.yaml',
                'gazebo_gui': LaunchConfiguration('gazebo_gui'),
                'launch_rviz': LaunchConfiguration('launch_rviz'),
            }.items()),
        # the controller manager only exists once Gazebo has loaded the robot
        TimerAction(period=8.0, actions=[Node(
            package='controller_manager', executable='spawner',
            arguments=['hande_left_controller', 'hande_right_controller',
                       '-c', '/controller_manager', '--controller-manager-timeout', '60'],
            output='screen')]),
        # one GripperCommand action for both fingers
        Node(package='ur3e_hande_sim', executable='hande_gripper_server.py',
             parameters=[{'use_sim_time': True}], output='screen'),
    ])
