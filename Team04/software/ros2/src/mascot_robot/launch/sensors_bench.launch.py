"""Bench-test launch for Raspberry Pi 4 with ONLY RPLIDAR C1 and Arducam B0176 connected (no motors, encoders, IMU, or ADC).

Starts:
  - robot_driver in fake-GPIO mode (provides static TF frames, stationary odom/imu/ready so perception and web UI work)
  - sllidar_node + scan_adapter (real RPLIDAR C1 -> /<robot>/scan in simulator layout, RELIABLE QoS)
  - camera_ros (real Arducam B0176 -> /<robot>/camera/image_raw & camera_info, falling back to nominal OV5647 intrinsics
    until checkerboard calibration is saved in config/calibration/<robot>.yaml)
  - mascot_perception objects node (live LiDAR + camera box/tower fusion)
  - operator_web (phone + laptop real-time web monitor & manual test UI on http://<pi-ip>:8080)

Usage on Raspberry Pi:
    ros2 launch mascot_robot sensors_bench.launch.py robot:=head
    ros2 launch mascot_robot sensors_bench.launch.py robot:=head lidar_port:=/dev/ttyUSB0 bench_lean_deg:=0.0
    ros2 launch mascot_robot sensors_bench.launch.py robot:=head lidar:=false   # camera only
    ros2 launch mascot_robot sensors_bench.launch.py robot:=head camera:=false  # lidar only
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    get = lambda k: LaunchConfiguration(k).perform(context)
    robot = get('robot')
    share = get_package_share_directory('mascot_robot')
    hw = os.path.join(share, 'launch', 'robot.launch.py')
    import importlib.util
    spec = importlib.util.spec_from_file_location('robot_launch', hw)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    cal = mod.calibration(robot, get('calibration'))
    mount = [float(x) for x in cal.get('mount_rpy_deg', [0.0, 0.0, 0.0])]
    scale = float(get('detect_scale'))
    lean = float(get('bench_lean_deg'))

    out = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(hw),
            launch_arguments={
                'robot': robot,
                'gpio': get('gpio'),
                'calibration': get('calibration'),
                'hold_at_ready': 'false',
                'imu': get('imu'),
                'hook_pot': 'false',
                'lidar': get('lidar'),
                'lidar_proxy': get('lidar_proxy'),
                'lidar_proxy_sources': get('lidar_proxy_sources'),
                'lidar_proxy_dx': get('lidar_proxy_dx'),
                'lidar_port': get('lidar_port'),
                'camera': get('camera'),
                'camera_width': get('camera_width'),
                'camera_height': get('camera_height'),
                'camera_format': get('camera_format'),
                'sensor_mode': get('sensor_mode'),
                'nominal_camera_info': 'true',
            }.items(),
        ),
    ]
    if get('perception').lower() == 'true':
        # FakeImu reports level gravity (0, 0, G), so imu_rest_deg=[0, 0] preserves bench_lean_deg cleanly.
        imu_rest = [0.0, 0.0] if get('gpio') == 'fake' else [float(x) for x in cal.get('imu_rest_deg', [0.818, 0.0])]
        out.append(Node(
            package='mascot_perception',
            executable='objects',
            name=f'objects_{robot}',
            output='screen',
            parameters=[{
                'robot': robot,
                'train': [robot],
                'mount_rpy_deg': mount,
                'lean_deg': lean,
                'imu_rest_deg': imu_rest,
                'detect_scale': scale,
                'fallback_nominal_intrinsics': True,
            }],
        ))
    if get('web').lower() == 'true':
        web_robots_raw = get('web_robots').strip()
        web_robots = ([r.strip() for r in web_robots_raw.split(',') if r.strip()]
                      if web_robots_raw and web_robots_raw != 'auto' else [robot])
        out.append(Node(
            package='mascot_robot',
            executable='operator_web',
            name='operator_web',
            output='screen',
            parameters=[{
                'robots': web_robots,
                'default_robot': robot,
                'port': int(get('web_port')),
                'detect_scale': scale,
                'mount_rpy_deg': mount,
                'lean_deg': lean,
            }],
        ))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='head', description='head | chest | abdomen'),
        DeclareLaunchArgument('gpio', default_value='fake', description='fake for LiDAR+Camera only bench (lgpio once motors/encoders are wired)'),
        DeclareLaunchArgument('imu', default_value='true', description='fake IMU in fake mode; set false if lgpio without GY-521'),
        DeclareLaunchArgument('calibration', default_value='', description='optional calibration yaml path'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('lidar_proxy', default_value='false', description='HEAD only: synthesize /head/scan from docked /chest/scan or /abdomen/scan'),
        DeclareLaunchArgument('lidar_proxy_sources', default_value='/chest/scan,/abdomen/scan'),
        DeclareLaunchArgument('lidar_proxy_dx', default_value='-0.15,-0.30'),
        DeclareLaunchArgument('lidar_port', default_value='auto', description='auto (/dev/rplidar -> /dev/ttyUSB0) or explicit device'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('camera_width', default_value='1280'),
        DeclareLaunchArgument('camera_height', default_value='960'),
        DeclareLaunchArgument('camera_format', default_value='RGB888'),
        DeclareLaunchArgument('sensor_mode', default_value='auto', description='auto (from calibration camera_sensor_mode), explicit W:H, or empty'),
        DeclareLaunchArgument('bench_lean_deg', default_value='0.0', description='chassis pitch on bench (0.0 flat desk, 0.818 resting on skids)'),
        DeclareLaunchArgument('detect_scale', default_value='0.5'),
        DeclareLaunchArgument('perception', default_value='true', description='run mascot_perception objects node'),
        DeclareLaunchArgument('web', default_value='true', description='serve phone/laptop live web console'),
        DeclareLaunchArgument('web_port', default_value='8080'),
        DeclareLaunchArgument('web_robots', default_value='auto', description='comma-separated robot tabs for operator_web (auto = [robot])'),
        OpaqueFunction(function=_nodes),
    ])
