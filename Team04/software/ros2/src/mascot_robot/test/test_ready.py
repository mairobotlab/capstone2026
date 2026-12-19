import time

import rclpy

from mascot_robot.robot_driver import RobotDriver


def test_head_says_ready_and_holds_its_gate_and_hook_closed():
    rclpy.init(args=['--ros-args', '-p', 'gpio:=fake', '-p', 'robot:=head'])
    node = RobotDriver()
    try:
        t_end = time.monotonic() + 5.0
        while time.monotonic() < t_end and not (node.ready and len(node.servo_sent) == 2):
            rclpy.spin_once(node, timeout_sec=0.05)
        assert node.ready
        assert node.servo_sent == {'gate': node.P['gate.pulse_closed_us'], 'hook': node.P['hook.pulse_locked_us']}
        assert node.rio.led == (0.0, 1.0, 0.0)
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()
