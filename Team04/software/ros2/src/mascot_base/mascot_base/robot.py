"""MASCOT robot constants and ROS frames, shared by simulator and real robot.
The geometry is copied from the CAD (cad/model-index.json); test/test_cad_geometry.py checks it.

Frames follow REP-103/105. base_link sits at the middle of the drive axle, on the
floor, x forward, y left, z up. The CAD/MuJoCo module frame has its origin at the
module's front edge with the robot driving towards -x, so

    base = (-(x_cad - 0.075), -y_cad, z_cad)

Side naming: the wiring guide and CAD call +y "L". Seen from the robot driving
forward, +y is its RIGHT side. Here "left"/"right" are always the robot's own sides:
    wheel_left  = CAD/wiring "R" motor (MDD3A M2, encoder pins 36/37)
    wheel_right = CAD/wiring "L" motor (MDD3A M1, encoder pins 29/31)
"""
import math

ROLES = ('head', 'chest', 'abdomen')
ROBOTS = ROLES + tuple(f'{r}2' for r in ROLES)   # a second set (simulation, 10-31): the same modules, names ending in 2
ROBOTS += tuple(f'{r}3' for r in ROLES)          # v3 MJ: a third set (simulation), appended (sim_bridge seeds by index)


def role(robot):
    """The module a robot is: 'head2' -> 'head'."""
    return robot.rstrip('0123456789')


CAD_NAME = {r: r.upper() for r in ROBOTS}                                    # (MuJoCo: HEAD2 is a HEAD)
HAS_GATE = {r: {'head': True, 'chest': False, 'abdomen': True}[role(r)] for r in ROBOTS}
HAS_HOOK = {r: {'head': True, 'chest': True, 'abdomen': False}[role(r)] for r in ROBOTS}

WHEEL_RADIUS = 0.030        # m, Pololu 1420 60 mm wheel
TRACK = 0.205               # m, wheel centre to wheel centre (CAD y = +-102.5 mm)
AXLE_X_CAD = 0.075          # m, drive axle in the module frame
DOCK_PITCH = 0.150          # m, docked module pitch
ENCODER_COUNTS_PER_REV = 1050.0   # A-channel rising edges per wheel turn: 7 PPR x 150:1 assumed, measure on arrival

# N20 12 V 200 rpm at 11.1 V (simulation/docs/Sim-Inputs-KO.md)
WHEEL_NO_LOAD_RAD_S = 200 * 2 * math.pi / 60 * 11.1 / 12
MAX_SPEED = WHEEL_NO_LOAD_RAD_S * WHEEL_RADIUS        # ~0.58 m/s

GATE_OPEN_DEG = 90.0        # command range 0 (closed) .. 90 (open)
HOOK_OPEN_DEG = 75.0        # command range 0 (locked) .. 75 (open)

# Sensor mounts in base_link, from the CAD datums (model-index.json)
LASER_XYZ = (0.075 - 0.086426, 0.0, 0.104797)       # RPLIDAR C1 scan centre (CAD lidar_datum)
LASER_PITCH_DEG = -0.818                              # C1 tilted back on its wedge plate (CAD lidar_tilt_deg): level when standing
REST_PITCH_DEG = 0.818                                # standing on wheels + front skids: nose down (tips 0.5 mm up, 35 mm ahead)
CAMERA_XYZ = (0.075 - 0.008, -0.034, 0.080)          # Arducam B0176, pitched down 17 deg
CAMERA_PITCH_DEG = 17.0
CAMERA_HFOV_DEG = 54.0
TAG_IDS = {'head': 10, 'chest': 20, 'head2': 11, 'chest2': 21}   # AprilTag 36h11 on the rear inset face (print/markers; set 2: simulation)
TAG_IDS.update(head3=12, chest3=22)                              # v3 MJ: set 3 (simulation)
TAG_XYZ = (0.075 - 0.06605, -0.034, 0.0745)          # its centre in base_link; it faces backwards (-x)
TAG_CODE_M = 0.009                                   # black square side (11.25 mm paper)
IMU_XYZ = {r: {'head': (0.075 - 0.1306, -0.0522, 0.070),     # GY-521 board centre (CAD *_IMU_GY521),
              'chest': (0.075 - 0.1306, -0.0522, 0.070),    # chip axes = base_link axes
              'abdomen': (0.075 - 0.0466, -0.0242, 0.070)}[role(r)] for r in ROBOTS}

LIDAR_SAMPLES = 500         # C1: 5 kHz sample rate at 10 Hz
LIDAR_RATE_HZ = 10.0
LIDAR_RANGE = (0.05, 12.0)  # m


def frame(robot, name):
    """Namespaced frame id, e.g. frame('head', 'base_link') -> 'head/base_link'."""
    return f'{robot}/{name}'


def static_frames(robot, camera_pitch_deg=CAMERA_PITCH_DEG, laser_yaw_deg=0.0):
    """(parent, child, xyz, rpy) for every fixed sensor frame of one robot."""
    return [
        (frame(robot, 'base_link'), frame(robot, 'laser'), LASER_XYZ, (0.0, math.radians(LASER_PITCH_DEG), math.radians(laser_yaw_deg))),
        (frame(robot, 'base_link'), frame(robot, 'camera_link'), CAMERA_XYZ,
         (0.0, math.radians(camera_pitch_deg), 0.0)),
        (frame(robot, 'camera_link'), frame(robot, 'camera_optical_frame'), (0.0, 0.0, 0.0),
         (-math.pi / 2, 0.0, -math.pi / 2)),
        (frame(robot, 'base_link'), frame(robot, 'imu_link'), IMU_XYZ[robot], (0.0, 0.0, 0.0)),
    ]


def quaternion_from_rpy(roll, pitch, yaw):
    """(x, y, z, w) for fixed-axis roll, pitch, yaw."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)
