"""Save camera frames on a robot's Pi (its service running), plus what the box detector makes of the last one:
    python3 - <robot> [n] [out_dir]  < frame_grab.py      (default 3 frames to ~/grab)
Then copy them to the PC for focus and colour checks (HSV windows: mascot_perception/boxes.py CLASSES)."""
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from mascot_base.ros_io import rgb_of
from sensor_msgs.msg import CameraInfo, Image

robot = sys.argv[1]
n_want = int(sys.argv[2]) if len(sys.argv) > 2 else 3
out = os.path.expanduser(sys.argv[3] if len(sys.argv) > 3 else '~/grab')
os.makedirs(out, exist_ok=True)
rclpy.init()
node = rclpy.create_node('frame_grab')
frames, info = [], {}
node.create_subscription(Image, f'/{robot}/camera/image_raw', lambda m: frames.append(m) if len(frames) < n_want else None, 2)
node.create_subscription(CameraInfo, f'/{robot}/camera/camera_info', lambda m: info.update(K=np.array(m.k, float).reshape(3, 3)), 2)
end = time.time() + 10.0
while len(frames) < n_want and time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.05)
stamp = time.strftime('%H%M%S')
for i, m in enumerate(frames):
    rgb = rgb_of(m)
    p = os.path.join(out, f'{robot}_{stamp}_{i}.png')
    cv2.imwrite(p, cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    g = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    print(f'{p}: {m.width}x{m.height} sharpness (Laplacian var, centre half) '
          f'{cv2.Laplacian(g[g.shape[0] // 4:3 * g.shape[0] // 4, g.shape[1] // 4:3 * g.shape[1] // 4], cv2.CV_64F).var():.0f}')
if not frames:
    sys.exit(f'no images from /{robot}/camera/image_raw in 10 s')
if 'K' in info:
    from mascot_perception.boxes import detect
    from mascot_perception.camera import FloorCamera
    try:
        for d in detect(rgb_of(frames[-1]), FloorCamera(info['K'])):
            print(f"  {d['cls']}{' (uncertain)' if d.get('uncertain') else ''}: xy {np.round(d['xy'], 3).tolist()} "
                  f"standing {d.get('standing')} length {d.get('length_m')} height {d.get('height_m')} px {d.get('px')}")
    except Exception as e:                                 # the detector's signature may differ: frames are saved anyway
        print(f'  detect() not run: {e}')
