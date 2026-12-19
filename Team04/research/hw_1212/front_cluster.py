import time, numpy as np, rclpy
from sensor_msgs.msg import LaserScan
rclpy.init(); n = rclpy.create_node('front_cluster'); S = []
n.create_subscription(LaserScan, '/abdomen/scan', S.append, 5)
t0 = time.time()
while time.time() - t0 < 4: rclpy.spin_once(n, timeout_sec=0.1)
cs = []
for s in S[-20:]:
    r = np.array(s.ranges, float); a = np.degrees(s.angle_min + np.arange(len(r)) * s.angle_increment); a = (a + 180) % 360 - 180
    m = np.isfinite(r) & (np.abs(a) < 40) & (r > 0.1) & (r < 0.35)
    if m.sum() >= 3: cs.append((a[m].min(), a[m].max(), np.median(r[m]), m.sum()))
c = np.array(cs); lo, hi = np.median(c[:, 0]), np.median(c[:, 1])
print(f'{len(cs)} scans: box spans {lo:+.1f} .. {hi:+.1f} deg, centre {(lo + hi) / 2:+.1f} deg, range {np.median(c[:, 2]):.3f} m, {np.median(c[:, 3]):.0f} points')
