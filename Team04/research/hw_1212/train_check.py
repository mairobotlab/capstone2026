"""One train motion through the real protocol (TrainPlan/TrainStatus, two-phase start, run_plan):
    python3 train_check.py head,chest 0.10 [angle_rad]
Prints each member's last status: state and progress (m or rad)."""
import os
import sys
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from mascot_skills.train import run_plan

rclpy.init()
n = rclpy.create_node('train_check')
ex = SingleThreadedExecutor()
ex.add_node(n)
threading.Thread(target=ex.spin, daemon=True).start()
time.sleep(3.0)                                            # discovery
members = sys.argv[1].split(',')
t0 = time.time()
res = run_plan(n, members, distance_m=float(sys.argv[2]), angle_rad=float(sys.argv[3]) if len(sys.argv) > 3 else 0.0)
print(f'{len(res)} of {len(members)} answered in {time.time() - t0:.1f} s')
for r, s in sorted(res.items()):
    print(f'  {r}: {s.state} progress {s.progress:+.4f}')
os._exit(0)                                                # (no executor teardown: it aborts at exit)
