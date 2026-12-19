"""Bring-up check of one wheel's encoder at full speed (wheel off the ground, robot_driver running, bring-up steps 1-2
done). Put a tape mark on the tyre and note where it points. The check drives the wheel `turns` turns forward by its
own count, the last turn slowly, and stops on the count; then as far back to the start. A count is 0.34 deg of the
wheel: after each run the mark must point where it started, within the few degrees the slow turn overshoots (printed).
A wheel that lost counts at speed turned further than its count says: its mark stands visibly past the start.

    ros2 run mascot_robot encoder_check --ros-args -p robot:=head -p wheel:=left
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class EncoderCheck(Node):
    def __init__(self):
        super().__init__('encoder_check')
        p = lambda k, v: self.declare_parameter(k, v).value
        self.robot, self.wheel = p('robot', 'head'), p('wheel', 'left')
        self.turns, self.fast, self.slow = float(p('turns', 20.0)), float(p('fast_duty', 1.0)), float(p('slow_duty', 0.2))
        self.i = ['left', 'right'].index(self.wheel)
        self.pub = self.create_publisher(Float64MultiArray, f'/{self.robot}/wheel_duty', 10)
        self.create_subscription(JointState, f'/{self.robot}/joint_states', self._js, 10)
        self.pos = self.p0 = None
        self.plan = []                                   # (target position, direction): forward, then back
        self.phase, self.t_phase, self.done = 'wait', 0.0, False
        self.create_timer(0.05, self._tick)

    def _js(self, m):
        if f'wheel_{self.wheel}_joint' in m.name:
            self.pos = m.position[m.name.index(f'wheel_{self.wheel}_joint')]

    def _duty(self, d):
        u = [0.0, 0.0]
        u[self.i] = d
        self.pub.publish(Float64MultiArray(data=u))

    def _go(self, phase):
        self.phase, self.t_phase, self.p_phase = phase, self.get_clock().now().nanoseconds * 1e-9, self.pos

    def _tick(self):
        if self.pos is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.phase == 'wait':
            self.p0 = self.pos
            self.plan = [(self.p0 + 2 * math.pi * self.turns, 1.0), (self.p0, -1.0)]
            self.get_logger().info(f'{self.robot} {self.wheel}: {self.turns:g} turns forward at duty {self.fast}, then back')
            self._go('fast')
        target, s = self.plan[0]
        left = s * (target - self.pos)                   # radians still to go
        if self.phase == 'fast':
            if now - self.t_phase > 1.0 and s * (self.pos - self.p_phase) < 0.5:
                self._duty(0.0)
                self.get_logger().error('the wheel did not move by its count: duty sign and encoder (bring-up step 1)')
                self.done = True
                return
            self._duty(s * self.fast if left > 2 * math.pi else 0.0)
            if left <= 2 * math.pi:
                self._go('settle')
        elif self.phase == 'settle':
            self._duty(0.0)
            if now - self.t_phase > 1.0:
                self._go('slow')
        elif self.phase == 'slow':
            self._duty(s * self.slow if left > 0 else 0.0)
            if left <= 0:
                self._go('stop')
        elif self.phase == 'stop':
            self._duty(0.0)
            if now - self.t_phase > 1.0:
                over = math.degrees(-left)
                self.get_logger().info(f'{"forward" if s > 0 else "back"}: stopped {over:.1f} deg past the count '
                                       f'({(self.pos - self.p0) / (2 * math.pi):.3f} turns from the start): the mark must '
                                       f'point {over:.0f} deg past where it started, {"forward" if s > 0 else "backward"}')
                self.plan.pop(0)
                if not self.plan:
                    self.done = True
                    return
                self._go('fast')


def main():
    rclpy.init()
    node = EncoderCheck()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node._duty(0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
