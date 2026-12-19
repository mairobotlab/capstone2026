import os, sys, time, rclpy
from mascot_interfaces.msg import TrainStatus
rclpy.init(); n = rclpy.create_node('status_only'); got = {}
n.create_subscription(TrainStatus, '/train/status', lambda m: got.__setitem__(m.robot, got.get(m.robot, 0) + 1), 50)
end = time.time() + float(sys.argv[1])
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
print('status msgs per robot:', got, flush=True); os._exit(0)
