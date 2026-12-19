"""MASCOT MuJoCo simulation with the robots' ROS 2 interface.

    ros2 launch mascot_sim sim.launch.py                    # worlds/search.yaml
    ros2 launch mascot_sim sim.launch.py world:=docked rviz:=true
    ros2 launch mascot_sim sim.launch.py viewer:=true              # MuJoCo's own window as well
    ros2 launch mascot_sim sim.launch.py world:=/path/to/my_world.yaml camera:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    share = get_package_share_directory('mascot_sim')
    world = LaunchConfiguration('world').perform(context)
    if not world.endswith('.yaml'):
        world = os.path.join(share, 'worlds', world + '.yaml')
    nodes = [Node(
        package='mascot_sim', executable='sim_bridge', name='mascot_sim', output='screen',
        parameters=[{
            'world': world,
            'sim_dir': LaunchConfiguration('sim_dir').perform(context),
            'realtime_factor': float(LaunchConfiguration('realtime_factor').perform(context)),
            'camera.enabled': LaunchConfiguration('camera').perform(context).lower() == 'true',
            'camera.width': int(LaunchConfiguration('camera_width').perform(context)),
            'camera.height': int(LaunchConfiguration('camera_height').perform(context)),
            'camera.rate': float(LaunchConfiguration('camera_rate').perform(context)),
            'camera.down_deg': float(LaunchConfiguration('camera_down_deg').perform(context)),
            'imu.enabled': LaunchConfiguration('imu').perform(context).lower() == 'true',
            'viewer': LaunchConfiguration('viewer').perform(context).lower() == 'true',
        }])]
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                          arguments=['-d', os.path.join(share, 'rviz', 'mascot.rviz')],
                          parameters=[{'use_sim_time': True}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='search', description='world name in worlds/ or a .yaml path'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('realtime_factor', default_value='1.0'),
        DeclareLaunchArgument('camera', default_value='true', description='render the three cameras'),
        DeclareLaunchArgument('camera_width', default_value='1280'),
        DeclareLaunchArgument('camera_height', default_value='960'),
        DeclareLaunchArgument('camera_rate', default_value='10.0'),
        DeclareLaunchArgument('camera_down_deg', default_value='17.0',
                              description='camera tilt below horizontal; the CAD has 17 (what-if override)'),
        DeclareLaunchArgument('imu', default_value='true', description='simulated GY-521 IMU'),
        DeclareLaunchArgument('viewer', default_value='false', description="MuJoCo's own viewer on the live simulation"),
        DeclareLaunchArgument('sim_dir', default_value='', description='software/simulation (found automatically)'),
        OpaqueFunction(function=_nodes),
    ])
