import math, time, numpy as np, rclpy
from sensor_msgs.msg import Imu, LaserScan
rclpy.init(); n = rclpy.create_node('imu_lidar_motion'); Q, L = [], []
n.create_subscription(Imu, '/abdomen/imu', lambda m: Q.append((time.time(), m.angular_velocity.z, m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z)), 1000)
n.create_subscription(LaserScan, '/abdomen/scan', lambda m: L.append((time.time(), m)), 20)
t0 = time.time()
while time.time() - t0 < 60: rclpy.spin_once(n, timeout_sec=0.05)
q = np.array(Q); t = q[:, 0] - t0
st = t < 2.0; bz = q[st, 1].mean()
tilt = lambda x, y, z: (math.degrees(math.atan2(-x, math.hypot(y, z))), math.degrees(math.atan2(y, z)))
p0, r0 = tilt(*q[st, 2:5].mean(0))
yaw = np.concatenate([[0], np.cumsum((q[1:, 1] - bz) * np.diff(q[:, 0]))])
def prof(s):
    r = np.array(s.ranges, float); r[~np.isfinite(r) | (r < 0.08) | (r > 4)] = np.nan; return r
ref = prof(L[0][1]); inc = math.degrees(L[0][1].angle_increment)
def lidar_turn(s):   # the shift (deg) that best maps the first scan onto this one = how far the robot turned (+ left)
    r = prof(s); best = None
    for k in range(-len(r) // 2, len(r) // 2):
        d = np.abs(np.roll(ref, k) - r); d = d[np.isfinite(d)]
        if len(d) > 100:
            c = np.median(d)
            if best is None or c < best[0]: best = (c, k)
    return -best[1] * inc, best[0]
print(f'{len(q)} imu, {len(L)} scans, gyro z bias left {math.degrees(bz):+.3f} deg/s')
for s in range(0, 60):
    m = (t >= s) & (t < s + 1)
    sc = [x for x in L if s <= x[0] - t0 < s + 1]
    if m.any():
        p, r = tilt(*q[m, 2:5].mean(0))
        lt, err = lidar_turn(sc[-1][1]) if sc else (float('nan'), 0)
        print(f't {s:2d}s  gyro yaw {math.degrees(yaw[m][-1]):+7.1f}  lidar turn {lt:+7.1f} (fit {err*1000:3.0f} mm)  pitch {p - p0:+6.1f}  roll {r - r0:+6.1f}')
