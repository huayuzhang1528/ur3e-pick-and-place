"""The Gazebo cell of ur3e_vision_sim with the obstacles of config/scene.yaml, and MoveIt.

    ros2 launch ur3e_moveit sim.launch.py [gui:=false]
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ur3e_moveit.scene import load_scene

BASE_HEIGHT = 0.76625       # of `base` in the Gazebo world, which is also turned by 180 degrees


def obstacle(name, box):
    size = ' '.join(str(s) for s in box['size'])
    shape = f'<geometry><box><size>{size}</size></box></geometry>'
    color = '<ambient>0.8 0.3 0.1 1</ambient><diffuse>0.8 0.3 0.1 1</diffuse>'
    sdf = (f'<sdf version="1.9"><model name="{name}"><static>true</static><link name="link">'
           f'<collision name="collision">{shape}</collision>'
           f'<visual name="visual">{shape}<material>{color}</material></visual>'
           '</link></model></sdf>')
    x, y, z = box['center']
    return Node(package='ros_gz_sim', executable='create', output='screen',
                arguments=['-string', sdf, '-name', name, '-x', str(-x), '-y', str(-y),
                           '-z', str(z + BASE_HEIGHT)])


def include(package, launch_file, **arguments):
    path = f'{get_package_share_directory(package)}/launch/{launch_file}'
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=arguments.items())


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='show the Gazebo window'),
        DeclareLaunchArgument('world', default_value='tools'),
        include('ur3e_vision_sim', 'sim.launch.py', gui=LaunchConfiguration('gui'),
                world=LaunchConfiguration('world')),
        include('ur3e_moveit', 'move_group.launch.py', use_sim_time='true'),
        *[obstacle(name, box) for name, box in (load_scene()['obstacles'] or {}).items()],
    ])
