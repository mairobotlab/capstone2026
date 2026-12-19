"""Read-only: 8 s of /<robot>/scan and /<robot>/imu -> nearest range per direction + accelerometer rest pitch/roll."""
import math, sys, time
import numpy as np, rclpy
from sensor_msgs.msg import Imu, LaserScan

r = sys.argv[1] if len(sys.argv) > 1 else 'abdomen'
rclpy.init(); n = rclpy.create_node('lidar_imu_check')
scans, acc = [], []
n.create_subscription(LaserScan, f'/{r}/scan', scans.append, 5)
n.create_subscription(Imu, f'/{r}/imu', lambda m: acc.append((m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z)), 1000)
t0 = time.time()
while time.time() - t0 < 8.0:
    rclpy.spin_once(n, timeout_sec=0.1)
print(f'scans {len(scans)}, imu samples {len(acc)}')
if scans:
    s = scans[-1]
    rng = np.array(s.ranges, float); ang = np.degrees(s.angle_min + np.arange(len(rng)) * s.angle_increment)
    ang = (ang + 180) % 360 - 180
    ok = np.isfinite(rng) & (rng > max(s.range_min, 0.05)) & (rng < s.range_max)
    for name, c in (('front', 0), ('left', 90), ('right', -90), ('back', 180)):
        d = np.abs((ang - c + 180) % 360 - 180) <= 15
        m = ok & d
        if m.any():
            i = np.flatnonzero(m)[np.argmin(rng[m])]
            print(f'{name:5s} ({c:+4d} deg +-15): nearest {rng[i]:.3f} m at {ang[i]:+.1f} deg')
        else:
            print(f'{name:5s}: no return')
    i = np.flatnonzero(ok)[np.argmin(rng[ok])]
    print(f'overall nearest {rng[i]:.3f} m at {ang[i]:+.1f} deg  (frame {s.header.frame_id}, {ok.sum()}/{len(rng)} valid)')
if acc:
    x, y, z = np.mean(acc, axis=0); sd = np.std(acc, axis=0)
    print(f'accel mean x {x:+.3f} y {y:+.3f} z {z:+.3f} m/s2 (std {sd.max():.3f}), |g| {math.sqrt(x*x+y*y+z*z):.3f}')
    print(f'imu_rest_deg: [{math.degrees(math.atan2(-x, math.hypot(y, z))):.3f}, {math.degrees(math.atan2(y, z)):.3f}]  (pitch + nose down, roll + left up)')
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, z / math.sqrt(x*x+y*y+z*z)))))
    print(f'board tilt from level {tilt:.1f} deg -> gyro_scale {math.cos(math.radians(tilt)) - 1:+.4f} (z gyro reads cos(tilt) of the yaw rate)')
