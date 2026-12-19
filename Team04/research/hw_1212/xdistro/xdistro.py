"""Humble <-> Jazzy check over Cyclone DDS: serve <me> publishes /x/<me>/status (TrainStatus), /x/<me>/scan
(LaserScan) and serves the action /x/<me>/dock (Dock); probe <me> <peer> counts the peer's messages for 5 s and sends
one Dock goal to the peer (feedback + result). Prints one PASS/FAIL line per link."""
import sys, time, rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, ActionClient
from rclpy.qos import qos_profile_sensor_data
from mascot_interfaces.msg import TrainStatus
from mascot_interfaces.action import Dock
from sensor_msgs.msg import LaserScan

def serve(me):
    n = Node(f'serve_{me}')
    ps, pl = n.create_publisher(TrainStatus, f'/x/{me}/status', 10), n.create_publisher(LaserScan, f'/x/{me}/scan', qos_profile_sensor_data)
    def tick():
        s = TrainStatus(); s.robot = me; ps.publish(s)
        l = LaserScan(); l.header.frame_id = f'{me}/laser'; l.ranges = [1.0] * 500; pl.publish(l)
    n.create_timer(0.1, tick)
    def execute(goal):
        f = Dock.Feedback(); f.phase = 'approach'; f.gap_mm = 12.5; goal.publish_feedback(f); time.sleep(0.2)
        goal.succeed(); r = Dock.Result(); r.latched = True; r.outcome = f'latched by {me} for {goal.request.follower}'; return r
    ActionServer(n, Dock, f'/x/{me}/dock', execute)
    rclpy.spin(n)

def probe(me, peer):
    n = Node(f'probe_{me}_{peer}')
    got = {'status': 0, 'scan': 0}
    n.create_subscription(TrainStatus, f'/x/{peer}/status', lambda m: got.__setitem__('status', got['status'] + (m.robot == peer)), 10)
    n.create_subscription(LaserScan, f'/x/{peer}/scan', lambda m: got.__setitem__('scan', got['scan'] + (len(m.ranges) == 500)), qos_profile_sensor_data)
    end = time.time() + 5
    while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
    c = ActionClient(n, Dock, f'/x/{peer}/dock'); fb = []
    ok_srv = c.wait_for_server(timeout_sec=5.0)
    res = None
    if ok_srv:
        fut = c.send_goal_async(Dock.Goal(leader='head', follower=me), feedback_callback=lambda m: fb.append(m.feedback.phase))
        rclpy.spin_until_future_complete(n, fut, timeout_sec=5.0)
        h = fut.result()
        if h is not None and h.accepted:
            rf = h.get_result_async(); rclpy.spin_until_future_complete(n, rf, timeout_sec=5.0)
            res = rf.result().result if rf.done() else None
    for k in ('status', 'scan'):
        print(f'{"PASS" if got[k] >= 30 else "FAIL"} {peer} -> {me} {k}: {got[k]} msgs in 5 s')
    print(f'{"PASS" if res is not None and res.latched and fb else "FAIL"} {me} -> {peer} Dock action: server {ok_srv}, feedback {fb}, result {None if res is None else res.outcome}')

rclpy.init()
serve(sys.argv[2]) if sys.argv[1] == 'serve' else probe(sys.argv[2], sys.argv[3])
