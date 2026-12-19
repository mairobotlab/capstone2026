"""Everything one robot runs for a mission, on its own Raspberry Pi: its hardware (mascot_robot robot.launch.py) and the
nodes the simulated missions start for it (mascot_mission/trials.py), with this robot's calibration
(mascot_robot/config/calibration/<robot>.yaml):

    every robot  train_agent                       (its camera mount: a follower watches its dock while driving)
    HEAD         objects (camera looks, the train), load_server
    mission_on   (default HEAD) the mission itself (sets:=1, count-free v3 mission): the map, the localization, the
                 planner and every decision, for the whole team (M2's units too), on that one robot's Pi, never on the
                 laptop; it waits for the operator's Start (/mission/start) and ends at a Stop (/train/stop).
                 Also starts operator_web (web:=true, port 8080) for phone/laptop live monitoring and manual control.
    ABDOMEN      unload_server                     (laser_yaw_deg 0: scan_adapter turned the scan already)
    m2:=true     CHEST and ABDOMEN: objects for themselves and dock_server (M2: they lead their own units, dock behind)

    ros2 launch mascot_skills robot_mission.launch.py robot:=head sets:=1   # on HEAD's Pi; chest, abdomen likewise
"""
import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TRAIN = ('head', 'chest', 'abdomen')


def _nodes(context):
    get = lambda k: LaunchConfiguration(k).perform(context)
    robot = get('robot')
    hw = os.path.join(get_package_share_directory('mascot_robot'), 'launch', 'robot.launch.py')
    import importlib.util                                 # the same calibration reader as robot.launch.py
    spec = importlib.util.spec_from_file_location('robot_launch', hw)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    cal = mod.calibration(robot, get('calibration'))
    mount = [float(x) for x in cal.get('mount_rpy_deg', [0.0, 0.0, 0.0])]
    rest = [float(x) for x in cal.get('imu_rest_deg', [0.818, 0.0])]
    scale = float(get('detect_scale'))
    m2_on = get('m2').lower() == 'true'
    planned_arg = get('planned').lower()
    planned = m2_on if planned_arg == 'auto' else (planned_arg == 'true')
    sets = int(get('sets')) or (1 if int(get('boxes')) > 0 else 0)
    nominal = get('nominal_camera_info').lower() == 'true'
    out = [IncludeLaunchDescription(PythonLaunchDescriptionSource(hw), launch_arguments={
               'robot': robot, 'calibration': get('calibration'), 'gpio': get('gpio'),
               'imu': get('imu'), 'hook_pot': get('hook_pot'),
               'lidar': get('lidar'), 'lidar_proxy': get('lidar_proxy'),
               'lidar_proxy_sources': get('lidar_proxy_sources'), 'lidar_proxy_dx': get('lidar_proxy_dx'),
               'lidar_port': get('lidar_port'), 'camera': get('camera'), 'sensor_mode': get('sensor_mode'),
               'hold_at_ready': get('hold_at_ready'), 'nominal_camera_info': get('nominal_camera_info')}.items()),
           Node(package='mascot_skills', executable='train_agent', name=f'train_agent_{robot}', output='screen',
                parameters=[{'robot': robot, 'mount_rpy_deg': mount, 'no_imu': get('no_imu')}])]
    if robot == 'head':
        out += [Node(package='mascot_perception', executable='objects', name='objects_head', output='screen',
                     parameters=[{'robot': robot, 'train': list(TRAIN), 'mount_rpy_deg': mount, 'imu_rest_deg': rest,
                                  'detect_scale': scale, 'fallback_nominal_intrinsics': nominal}]),
                Node(package='mascot_skills', executable='load_server', name='load_server', output='screen',
                     parameters=[{'robot': robot, 'mount_rpy_deg': mount, 'imu_rest_deg': rest, 'detect_scale': scale}])]
    if robot == get('mission_on') and sets > 0:
        out.append(Node(package='mascot_mission', executable='mission', name='mission', output='screen',
                        parameters=[{'sets': sets, 'members': list(TRAIN), 'one_per_trip': True,
                                     'd3': m2_on, 'planned': planned, 'wait_start': True,
                                     'dump': os.path.expanduser(time.strftime('~/mascot_missions/mission_%Y%m%d_%H%M%S.npz'))}]))
    if robot == get('mission_on') and get('web').lower() == 'true':
        out.append(Node(package='mascot_robot', executable='operator_web', name='operator_web', output='screen',
                        parameters=[{'robots': list(TRAIN), 'default_robot': robot, 'port': int(get('web_port')),
                                     'detect_scale': scale, 'mount_rpy_deg': mount}]))
    if robot == 'abdomen':
        out.append(Node(package='mascot_skills', executable='unload_server', name='unload_server', output='screen',
                        parameters=[{'robot': robot, 'laser_yaw_deg': 0.0}]))
    if m2_on and robot in ('chest', 'abdomen'):
        out.append(Node(package='mascot_perception', executable='objects', name=f'objects_{robot}', output='screen',
                        parameters=[{'robot': robot, 'train': [robot], 'mount_rpy_deg': mount, 'imu_rest_deg': rest,
                                     'detect_scale': scale, 'fallback_nominal_intrinsics': nominal}]))
    dock_arg = get('dock_server').lower()
    run_dock = (robot in ('chest', 'abdomen')) if dock_arg == 'auto' else (dock_arg == 'true')
    if run_dock and robot in ('chest', 'abdomen'):
        dock_params = {'robot': robot, 'mount_rpy_deg': mount,
                       'require_hook_pot': get('hook_pot').lower() == 'true'}
        if cal.get('tag_xyz'):
            dock_params['tag_xyz'] = [float(x) for x in cal['tag_xyz']]
        out.append(Node(package='mascot_skills', executable='dock_server', name=f'dock_server_{robot}', output='screen',
                        parameters=[dock_params]))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', description='head | chest | abdomen'),
        DeclareLaunchArgument('calibration', default_value='', description="this robot's calibration (default mascot_robot config/calibration/<robot>.yaml)"),
        DeclareLaunchArgument('m2', default_value='false', description='M2 (split and merge): objects on CHEST and ABDOMEN too'),
        DeclareLaunchArgument('dock_server', default_value='auto', description='run dock_server on chest/abdomen (auto=true on chest/abdomen, zero idle CPU)'),
        DeclareLaunchArgument('planned', default_value='auto', description='use v3 planned composition (auto=true when m2:=true; true|false)'),
        DeclareLaunchArgument('sets', default_value='0', description='count-free v3 mission sets (0 = no mission node, 1 = single 3-robot set)'),
        DeclareLaunchArgument('boxes', default_value='0', description='deprecated v1 alias: any value > 0 sets sets:=1'),
        DeclareLaunchArgument('mission_on', default_value='head', description="the one robot whose Pi runs the mission: every unit's decisions"),
        DeclareLaunchArgument('detect_scale', default_value='0.5', description='boxes detected on the camera image scaled by '
                              'this (0.5: ~4x faster for a Pi 4; in MuJoCo as good as 1.0: identify 11/11, LoadBox 44/44)'),
        DeclareLaunchArgument('web', default_value='true', description='serve phone/laptop web console on mission_on Pi'),
        DeclareLaunchArgument('web_port', default_value='8080', description='HTTP port for operator_web'),
        DeclareLaunchArgument('gpio', default_value='lgpio'),
        DeclareLaunchArgument('imu', default_value='true'),
        DeclareLaunchArgument('hook_pot', default_value='true'),
        DeclareLaunchArgument('no_imu', default_value='', description='robots without an IMU, comma list, the same on every robot (train turns by the others)'),
        DeclareLaunchArgument('hold_at_ready', default_value='true'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('lidar_proxy', default_value='false', description='HEAD only: synthesize /head/scan from docked /chest/scan or /abdomen/scan'),
        DeclareLaunchArgument('lidar_proxy_sources', default_value='/chest/scan,/abdomen/scan'),
        DeclareLaunchArgument('lidar_proxy_dx', default_value='-0.15,-0.30'),
        DeclareLaunchArgument('lidar_port', default_value='auto'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('sensor_mode', default_value='auto', description='auto (from calibration camera_sensor_mode), explicit W:H, or empty'),
        DeclareLaunchArgument('nominal_camera_info', default_value='false'),
        OpaqueFunction(function=_nodes),
    ])
