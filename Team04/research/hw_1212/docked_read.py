"""What the dock skill's camera reads for a pair docked BY HAND (on the follower's Pi, its service running):
    python3 - <follower> <leader> [seconds]  < docked_read.py
Same functions as dock.py's seat check (tags.find, tags.leader_pose, FloorCamera with the calibration's mount and
lean): prints the median gap (x - DOCK_PITCH), across and yaw, and their 10-90 % spread. The skill calls a push
seated within 3.5 mm, 2.2 mm, 6 deg (seat_gap_max_mm, seat_offset_max_mm, seat_yaw_max_deg)."""
import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from mascot_base.robot import DOCK_PITCH, REST_PITCH_DEG, TAG_IDS
from mascot_base.ros_io import rgb_of
from mascot_perception.camera import FloorCamera
from mascot_perception.tags import find, leader_pose
from sensor_msgs.msg import CameraInfo, Image

fol, lead = sys.argv[1], sys.argv[2]
secs = float(sys.argv[3]) if len(sys.argv) > 3 else 6.0
cal = yaml.safe_load(open(os.path.join(get_package_share_directory('mascot_robot'), 'config', 'calibration', f'{fol}.yaml')))
mount = tuple(float(v) for v in cal.get('mount_rpy_deg', [0.0, 0.0, 0.0]))
rclpy.init()
n = rclpy.create_node('docked_read')
K, frames = {}, []
n.create_subscription(CameraInfo, f'/{fol}/camera/camera_info', lambda m: K.update(K=np.array(m.k, float).reshape(3, 3), D=np.array(m.d, float)), 2)
n.create_subscription(Image, f'/{fol}/camera/image_raw', lambda m: frames.append(m) if len(frames) < 60 else None, 2)
end = time.time() + secs
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.05)
if not K or not frames:
    sys.exit(f'no camera_info or images from /{fol}/camera')
cam = FloorCamera(K['K'], K['D'], mount_rpy_deg=mount, lean_deg=REST_PITCH_DEG)
tid, poses = TAG_IDS[lead], []
for m in frames:
    c = find(cv2.cvtColor(rgb_of(m), cv2.COLOR_RGB2GRAY), want=tid).get(tid)
    p = None if c is None else leader_pose(c, cam)
    if p is not None:
        poses.append(p)
print(f'{fol} behind {lead}: tag {tid} in {len(poses)} of {len(frames)} frames (mount {mount}, fx {K["K"][0, 0]:.0f})')
if poses:
    a = np.array(poses)
    for name, v in (('gap mm', (a[:, 0] - DOCK_PITCH) * 1000), ('across mm', a[:, 1] * 1000), ('yaw deg', np.degrees(a[:, 2]))):
        print(f'  {name:9s} median {np.median(v):+7.2f}   10-90 % {np.percentile(v, 10):+7.2f} .. {np.percentile(v, 90):+7.2f}')
