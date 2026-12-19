"""One MASCOT robot on its Raspberry Pi 4: driver + RPLIDAR C1 (through scan_adapter) + camera, all under /<robot>.

    ros2 launch mascot_robot robot.launch.py robot:=head
    ros2 launch mascot_robot robot.launch.py robot:=chest lidar_port:=/dev/ttyUSB0 camera:=false
    ros2 launch mascot_robot robot.launch.py robot:=head gpio:=fake lidar:=false camera:=false   # PC test

The robot's own calibration (config/calibration/<robot>.yaml, or calibration:=<file>) gives the driver its gyro scale
and wheel sizes, scan_adapter the C1's zero (laser_yaw_deg) and camera_ros its intrinsics (camera_info_url).
sllidar_node publishes scan_raw; scan_adapter turns it into scan as the simulator lays it out (mascot_robot/scan_adapter).
Needs sllidar_ros2 (built from source) and camera_ros (ros-humble-camera-ros) on the robot.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DRIVER_KEYS = ('gyro_scale', 'wheel_radius_left', 'wheel_radius_right')


def calibration(robot, path=''):
    """The robot's calibration file as a dict (config/calibration/<robot>.yaml unless path is given)."""
    path = path or os.path.join(get_package_share_directory('mascot_robot'), 'config', 'calibration', f'{robot}.yaml')
    with open(path) as f:
        return yaml.safe_load(f) or {}


def resolve_lidar_port(port):
    """Resolve 'auto' to the udev symlink /dev/rplidar when present, else /dev/ttyUSB0."""
    if port != 'auto':
        return port
    return '/dev/rplidar' if os.path.exists('/dev/rplidar') else '/dev/ttyUSB0'


def _nodes(context):
    get = lambda k: LaunchConfiguration(k).perform(context)
    robot = get('robot')
    share = get_package_share_directory('mascot_robot')
    config = get('config') or os.path.join(share, 'config', 'robot.yaml')
    cal = calibration(robot, get('calibration'))
    driver_params = {
        'robot': robot,
        'gpio': get('gpio'),
        'hold_at_ready': get('hold_at_ready').lower() == 'true',
        'hook.pot': get('hook_pot').lower() == 'true',
        **{k: float(cal[k]) for k in DRIVER_KEYS if k in cal},
    }
    if get('imu').lower() != 'true':          # imu:=false turns it off; true leaves robot.yaml in charge (C: imu.enabled false)
        driver_params['imu.enabled'] = False
    nodes = [Node(package='mascot_robot', executable='robot_driver', name='robot_driver', namespace=robot,
                  output='screen', parameters=[config, driver_params])]
    use_lidar_proxy = get('lidar_proxy').lower() == 'true' and robot == 'head'
    if use_lidar_proxy:
        sources = [s.strip() for s in get('lidar_proxy_sources').split(',') if s.strip()]
        dxs = [float(x.strip()) for x in get('lidar_proxy_dx').split(',') if x.strip()]
        nodes.append(Node(package='mascot_robot', executable='head_scan_proxy', name='head_scan_proxy',
                          output='screen', parameters=[{'source_topics': sources,
                                                        'source_dx': dxs,
                                                        'output_topic': f'/{robot}/scan',
                                                        'frame_id': f'{robot}/laser'}]))
    elif get('lidar').lower() == 'true':
        nodes.append(Node(package='sllidar_ros2', executable='sllidar_node', name='lidar', namespace=robot, output='screen',
                          parameters=[{'channel_type': 'serial',
                                       'serial_port': resolve_lidar_port(get('lidar_port')),
                                       'serial_baudrate': int(get('lidar_baudrate')),
                                       'frame_id': f'{robot}/laser', 'inverted': False, 'angle_compensate': True,
                                       'scan_mode': get('lidar_scan_mode')}],
                          remappings=[('scan', 'scan_raw')]))
        nodes.append(Node(package='mascot_robot', executable='scan_adapter', name='scan_adapter', namespace=robot,
                          output='screen', parameters=[{'laser_yaw_deg': float(cal.get('laser_yaw_deg', 0.0)),
                                                        'frame_id': f'{robot}/laser'}]))
    if get('camera').lower() == 'true':
        cam_info_url = str(cal.get('camera_info_url', '') or '')
        if not cam_info_url and get('nominal_camera_info').lower() == 'true':
            nominal_file = str(cal.get('camera_nominal_info', 'ov5647_nominal_1280x960.yaml') or 'ov5647_nominal_1280x960.yaml')
            cam_info_url = 'file://' + os.path.join(share, 'config', 'calibration', nominal_file)
        cam_params = {
            'width': int(get('camera_width')),
            'height': int(get('camera_height')),
            'format': get('camera_format'),
            'frame_id': f'{robot}/camera_optical_frame',
            'FrameDurationLimits': [100000, 100000],     # 10 fps, as in the simulator
        }
        sm = get('sensor_mode')
        if sm == 'auto':
            sm = str(cal.get('camera_sensor_mode', '1296:972') or '')
        if sm:
            cam_params['sensor_mode'] = sm
        if cal.get('camera_orientation'):
            cam_params['orientation'] = int(cal['camera_orientation'])
        if cam_info_url:
            cam_params['camera_info_url'] = cam_info_url
        nodes.append(Node(package='camera_ros', executable='camera_node', name='camera', namespace=robot, output='screen',
                          parameters=[cam_params]))
        if cal.get('camera_focus') is not None:   # B0176: its VCM forgets the focus at power-off, so set it every start
            nodes.append(ExecuteProcess(cmd=['ros2', 'run', 'mascot_robot', 'focus', '--set', str(int(cal['camera_focus']))],
                                        output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', description='head | chest | abdomen'),
        DeclareLaunchArgument('gpio', default_value='lgpio', description='lgpio on the Pi, fake for a PC or sensors-only bench test'),
        DeclareLaunchArgument('config', default_value='', description='driver yaml (default config/robot.yaml)'),
        DeclareLaunchArgument('calibration', default_value='', description="this robot's calibration (default config/calibration/<robot>.yaml)"),
        DeclareLaunchArgument('hold_at_ready', default_value='true', description='drive gate/hook closed at READY (false for bench tests)'),
        DeclareLaunchArgument('imu', default_value='true', description='enable GY-521 IMU (false if not wired yet)'),
        DeclareLaunchArgument('hook_pot', default_value='true', description='enable ADS1115 hook pot (false if not wired yet)'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('lidar_proxy', default_value='false', description='HEAD only: synthesize /head/scan from docked /chest/scan or /abdomen/scan'),
        DeclareLaunchArgument('lidar_proxy_sources', default_value='/chest/scan,/abdomen/scan', description='priority-ordered donor LaserScan topics for head_scan_proxy'),
        DeclareLaunchArgument('lidar_proxy_dx', default_value='-0.15,-0.30', description='donor x offsets in head/base_link [m] (H-C-A: chest -0.15, abdomen -0.30; H-A: LIDAR_PROXY_SOURCES=/abdomen/scan LIDAR_PROXY_DX=-0.15)'),
        DeclareLaunchArgument('lidar_port', default_value='auto', description='auto (/dev/rplidar -> /dev/ttyUSB0) or explicit path'),
        DeclareLaunchArgument('lidar_baudrate', default_value='460800'),
        DeclareLaunchArgument('lidar_scan_mode', default_value='Standard'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('camera_width', default_value='1280'),
        DeclareLaunchArgument('camera_height', default_value='960'),
        DeclareLaunchArgument('camera_format', default_value='RGB888', description='libcamera pixel format (RGB888 -> ROS bgr8)'),
        DeclareLaunchArgument('sensor_mode', default_value='auto', description='auto (from calibration camera_sensor_mode), explicit W:H, or empty'),
        DeclareLaunchArgument('nominal_camera_info', default_value='false', description='fall back to nominal camera intrinsics if uncalibrated'),
        OpaqueFunction(function=_nodes),
    ])
