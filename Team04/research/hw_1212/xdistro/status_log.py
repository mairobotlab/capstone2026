import os, sys, time, rclpy
from mascot_interfaces.msg import TrainStatus
rclpy.init(); n = rclpy.create_node('status_log_' + sys.argv[2]); rows = []
n.create_subscription(TrainStatus, '/train/status', lambda m: rows.append((m.robot, m.plan_id, m.state, m.segment, m.reason, m.stamp.sec, m.stamp.nanosec)), 100)
end = time.time() + float(sys.argv[1])
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.02)
with open(f'/x/status_{sys.argv[2]}.txt' if os.path.isdir('/x') else f'status_{sys.argv[2]}.txt', 'w') as f:
    for r in rows: f.write('|'.join(map(str, r)) + '\n')
os._exit(0)
