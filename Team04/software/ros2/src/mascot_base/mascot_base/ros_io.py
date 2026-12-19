"""The ROS interface of one MASCOT robot, identical in simulation and on the robot.

Topics (absolute, under /<robot>/, robot = head | chest | abdomen):

  subscribed
    cmd_vel         geometry_msgs/Twist         linear.x m/s (+ forward), angular.z rad/s (+ left); wheel speeds
                                                closed on the encoders, yaw rate on the gyro when there is one
    cmd_drive       std_msgs/Float64MultiArray  [kind (0 run, 1 turn), speed (m/s or rad/s, signed), gx, gy, g_yaw,
                                                accel]: as cmd_vel, and where the move ends in this robot's own
                                                odometry (a run: the line through (gx, gy) across heading g_yaw; a
                                                turn: heading g_yaw). The base itself keeps its speed to what it can
                                                still brake from at accel before that end, holds once there, and
                                                raises its speed by at most accel: a late command (the train
                                                agent's tick held up 0.2-0.36 s on a loaded machine) cannot carry it
                                                past the end (a lone module ran on 30-72 mm, then back and forth)
    wheel_duty      std_msgs/Float64MultiArray  [left, right] raw motor duty -1..1, bypasses the
                                                speed loop (for tests); cmd_vel takes over again
                                                once it is published
    gate/command    std_msgs/Float64            deg, 0 closed .. 90 open    (head, abdomen)
    hook/command    std_msgs/Float64            deg, 0 locked .. 75 open    (head, chest)
    status_led      std_msgs/ColorRGBA          r, g, b 0..1

  published
    joint_states    sensor_msgs/JointState      wheel_left_joint, wheel_right_joint (encoder
                                                angle rad, speed rad/s), gate_joint (the last command in
                                                rad: no feedback), hook_joint (its potentiometer, rad; the
                                                command without one); the simulator puts the true angles
                                                on ground_truth/joint_states
    odom            nav_msgs/Odometry           wheel odometry (heading from the gyro when there is one),
                                                <robot>/odom -> <robot>/base_link; the wheels' sizes and the
                                                gyro's scale from bring-up, its bias re-estimated at standstill
    imu             sensor_msgs/Imu             GY-521 (MPU-6050): angular velocity and acceleration in
                                                <robot>/imu_link (= base_link axes), no orientation
    tf              <robot>/odom -> <robot>/base_link, plus the static sensor frames

Commands older than cmd_timeout stop the wheels.
"""
import math

import numpy as np
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import ColorRGBA, Float64, Float64MultiArray
from tf2_ros import StaticTransformBroadcaster

from .control import WheelOdometry, WheelSpeedController, YawRateLoop, clamp_twist, wheel_speeds
from .robot import CAMERA_PITCH_DEG, GATE_OPEN_DEG, HAS_GATE, HAS_HOOK, HOOK_OPEN_DEG, WHEEL_RADIUS, frame, quaternion_from_rpy, static_frames


def every(node, period, callback, callback_group=None):
    """node.create_timer(period, callback, callback_group=callback_group), without Humble's wake-ups for nothing under
    simulated time. Humble's rcl_wait takes a ROS-time timer's time to its next call (simulated s) as a wall timeout,
    and the simulated clock stands still between /clock messages, so in a simulation slower than real time an idle
    node's executor woke 1000-2000 times a wall second (0.25-0.38 CPU per node, measured 2026-10-08). Under use_sim_time
    the clock's own updates check it instead. Once the clock passes its due time, the executor calls it in
    callback_group, after the clock has moved. Missed periods are skipped, and a clock going back (a reset) starts it
    again, as rcl's timer does."""
    if not node.get_parameter('use_sim_time').value:
        return node.create_timer(period, callback, callback_group=callback_group)
    gc, due, period = node.create_guard_condition(callback, callback_group), [None], round(period * 1e9)

    def moved(_):
        now = node.get_clock().now().nanoseconds
        if due[0] is None or now < due[0] - period:
            due[0] = now + period
        elif now >= due[0]:
            due[0] += period * ((now - due[0]) // period + 1)
            gc.trigger()
    gc.jump = node.get_clock().create_jump_callback(       # kept here: the clock holds no reference to it
        JumpThreshold(min_forward=Duration(nanoseconds=1), min_backward=Duration(nanoseconds=-1)), post_callback=moved)
    return gc


def transform(stamp, parent, child, xyz, quat):
    t = TransformStamped()
    t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
    q = t.transform.rotation
    q.x, q.y, q.z, q.w = quat
    return t


GYRO_VAR = (0.003) ** 2        # (rad/s)^2, MPU-6050 at 100 Hz after bias removal
ZUPT_HALVES = 0.0015           # rad/s: a still window's halves must agree this well (0.09 deg/s; sim noise 0.035)
ZUPT_STEP = 0.0017             # rad/s: the most one window moves the bias estimate (0.1 deg/s)
ACCEL_VAR = (0.04) ** 2        # (m/s^2)^2


def rgb_of(msg):
    """A sensor_msgs/Image as a height x width x 3 RGB array: rgb8 (the simulator) or bgr8 (camera_ros's RGB888 on the
    robot, which libcamera stores blue first), rows padded to msg.step allowed."""
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :3 * msg.width].reshape(msg.height, msg.width, 3)
    if msg.encoding == 'bgr8':
        return np.ascontiguousarray(a[:, :, ::-1])
    if msg.encoding != 'rgb8':
        raise ValueError(f'camera image encoding {msg.encoding!r}: rgb8 or bgr8 expected')
    return a


def imu_msg(stamp, frame_id, gyro, accel):
    """sensor_msgs/Imu as the GY-521 gives it: rates and accelerations, no orientation."""
    m = Imu()
    m.header.stamp, m.header.frame_id = stamp, frame_id
    m.orientation_covariance[0] = -1.0
    m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = (float(v) for v in gyro)
    m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = (float(v) for v in accel)
    for i in (0, 4, 8):
        m.angular_velocity_covariance[i], m.linear_acceleration_covariance[i] = GYRO_VAR, ACCEL_VAR
    return m


def publish_static_frames(node, robots, extra=(), camera_pitch_deg=CAMERA_PITCH_DEG, laser_yaw_deg=0.0):
    """Latch every fixed sensor frame of the given robots (and extra transforms)."""
    b = StaticTransformBroadcaster(node)
    stamp = node.get_clock().now().to_msg()
    ts = [transform(stamp, p, c, xyz, quaternion_from_rpy(*rpy))
          for r in robots for p, c, xyz, rpy in static_frames(r, camera_pitch_deg, laser_yaw_deg)]
    b.sendTransform(ts + [transform(stamp, *e) for e in extra])
    return b


class RobotIO:
    """Subscriptions, wheel control, odometry and state publishing for one robot."""

    def __init__(self, node, robot, tf_broadcaster, cmd_timeout=0.5, now=None, wheel_radius=(WHEEL_RADIUS, WHEEL_RADIUS),
                 gyro_scale=0.0):
        """now: clock in seconds for command timeouts (default: the node clock). wheel_radius (left, right, m) and
        gyro_scale (the gyro reads (1 + gyro_scale) x the true rate): the bring-up calibration."""
        self.node, self.robot, self.tf = node, robot, tf_broadcaster
        self._clock = now
        self.has_gate, self.has_hook = HAS_GATE[robot], HAS_HOOK[robot]
        self.cmd_timeout = cmd_timeout
        self.ctrl = (WheelSpeedController(), WheelSpeedController())
        self.radius, self.gyro_scale = tuple(wheel_radius), gyro_scale
        self.odom = WheelOdometry(self.radius)
        self.bias, self.zupt, self.still_since = 0.0, [], None   # the gyro bias left, re-estimated standing still
        self.cmd = (0.0, 0.0)             # commanded (v m/s, w rad/s)
        self.target = (0.0, 0.0)          # wheel speed targets, rad/s
        self.yaw_loop = YawRateLoop()
        self.saturated = False            # a motor at full duty in the last control step
        self.duty_override = None         # (left, right) from wheel_duty
        self.goal = None                  # (kind, gx, gy, g_yaw, accel) from cmd_drive: where the move ends
        self.wheel_target = (0.0, 0.0)    # the wheel speeds the last control step asked for, rad/s
        self.u = 0.0                      # the speed the goal let the base drive last step (m/s or rad/s)
        self.last_cmd = None              # time (s) of the last cmd_vel / wheel_duty
        self.gate_cmd = self.hook_cmd = None
        self.led = (0.0, 0.0, 0.0)
        self.dyaw = None                  # gyro yaw summed since the last control step (gyro_sample)
        ns = f'/{robot}/'
        node.create_subscription(Twist, ns + 'cmd_vel', self._on_twist, 10)
        node.create_subscription(Float64MultiArray, ns + 'cmd_drive', self._on_drive, 10)
        node.create_subscription(Float64MultiArray, ns + 'wheel_duty', self._on_duty, 10)
        node.create_subscription(ColorRGBA, ns + 'status_led', self._on_led, 10)
        if self.has_gate:
            node.create_subscription(Float64, ns + 'gate/command', self._on_gate, 10)
        if self.has_hook:
            node.create_subscription(Float64, ns + 'hook/command', self._on_hook, 10)
        self.pub_js = node.create_publisher(JointState, ns + 'joint_states', 10)
        self.pub_odom = node.create_publisher(Odometry, ns + 'odom', 10)

    def _now(self):
        return self._clock() if self._clock else self.node.get_clock().now().nanoseconds * 1e-9

    def _on_twist(self, msg):
        v, w = clamp_twist(msg.linear.x, msg.angular.z)
        self.cmd, self.target = (v, w), wheel_speeds(v, w, self.radius)
        self.duty_override, self.last_cmd, self.goal = None, self._now(), None

    def _on_drive(self, msg):
        if len(msg.data) != 6:
            return
        kind, u, gx, gy, g_yaw, accel = (float(x) for x in msg.data)
        v, w = clamp_twist(0.0 if kind else u, u if kind else 0.0)
        if self.goal is None or self.cmd == (0.0, 0.0):
            self.u = 0.0                  # a move starts from rest (its ramp from 0)
        self.cmd, self.target = (v, w), wheel_speeds(v, w, self.radius)
        self.goal = None if (v, w) == (0.0, 0.0) or accel <= 0.0 else (int(kind), gx, gy, g_yaw, accel)
        self.duty_override, self.last_cmd = None, self._now()

    def _goal_limited(self, dt):
        """The commanded (v, w), kept to what the base can still brake from at the goal's accel before the move's end
        (its own odometry, every control step) and raised by at most accel x dt; (0, 0) at or past the end in the
        commanded direction (the hold then keeps it there)."""
        v, w = self.cmd
        if self.goal is None:
            return v, w
        kind, gx, gy, g_yaw, accel = self.goal
        o = self.odom
        if kind:                          # the angle still to turn the way it is told to, 0..2 pi: beyond 1.25 pi
            u = w                         # it is past the end (a turn is 180 deg at most; 0 when just past it)
            ahead = (math.copysign(1.0, u) * (g_yaw - o.yaw)) % (2 * math.pi)
            left = math.copysign(ahead if ahead <= 1.25 * math.pi else 0.0, u)
        else:
            left = (gx - o.x) * math.cos(g_yaw) + (gy - o.y) * math.sin(g_yaw)
            u = v
        if u * left <= 0.0:               # there, or past it the way it was told to go: stop
            self.u = 0.0
            return 0.0, 0.0
        cap = math.sqrt(2.0 * accel * abs(left))
        mag = min(abs(u), cap, abs(self.u) + accel * dt)
        self.u = math.copysign(mag, u)
        return (0.0, self.u) if kind else (self.u, 0.0)

    def _on_duty(self, msg):
        if len(msg.data) == 2:
            self.duty_override = tuple(max(-1.0, min(1.0, float(x))) for x in msg.data)
            self.last_cmd, self.goal = self._now(), None

    def _on_gate(self, msg):
        self.gate_cmd = max(0.0, min(GATE_OPEN_DEG, float(msg.data)))

    def _on_hook(self, msg):
        self.hook_cmd = max(0.0, min(HOOK_OPEN_DEG, float(msg.data)))

    def _on_led(self, msg):
        self.led = (msg.r, msg.g, msg.b)

    def gyro_sample(self, rate, dt):
        """One gyro z sample (rad/s, the start-up bias removed) covering dt seconds, corrected by the gyro's scale from
        bring-up and by the bias left, re-estimated whenever the robot stands still (a zero-velocity update: an
        MPU-6050's bias drifts as it warms up): after 0.5 s still, each 1 s window whose halves agree (a neighbour
        pushing the robot round would make them differ) moves the estimate by at most ZUPT_STEP (a slow push round
        that the halves miss moves it little). A docked train stands still some 2 s between moves: one window. Every sample goes into the heading, so a train that turns in jerks
        (its wheels scrub) is not aliased by sampling once per control step."""
        if self.still_since is not None and self._now() - self.still_since >= 0.5:
            self.zupt.append(rate)
            if len(self.zupt) * dt >= 1.0 - 1e-9:
                h = len(self.zupt) // 2
                a, b = sum(self.zupt[:h]) / h, sum(self.zupt[h:]) / (len(self.zupt) - h)
                if abs(a - b) < ZUPT_HALVES:
                    self.bias += max(-ZUPT_STEP, min(ZUPT_STEP, (a + b) / 2 - self.bias))
                self.zupt = []
        else:
            self.zupt = []
        self.dyaw = (self.dyaw or 0.0) + (rate - self.bias) / (1.0 + self.gyro_scale) * dt

    def reset(self):
        self.odom.reset()
        self.dyaw = None
        for c in self.ctrl:
            c.reset()
        self.yaw_loop.reset()
        self.saturated = False
        self.cmd, self.target, self.duty_override, self.last_cmd = (0.0, 0.0), (0.0, 0.0), None, None
        self.goal, self.u = None, 0.0
        self.zupt, self.still_since = [], None

    def update(self, stamp, dt, wheel_pos, wheel_vel, gate_deg=None, hook_deg=None, yaw_rate=None):
        """One control step. wheel_pos/vel: (left, right), forward positive. yaw_rate: gyro z (rad/s, base_link) or
        None; gyro samples given through gyro_sample() since the last step take its place (their mean rate). With
        neither, heading comes from the wheels. Returns the motor duty (left, right) to apply."""
        now = self._now()
        if self.dyaw is not None:
            yaw_rate, self.dyaw = self.dyaw / dt, None
        stale = self.last_cmd is None or now - self.last_cmd > self.cmd_timeout
        idle = stale or (self.cmd == (0.0, 0.0) and self.duty_override in (None, (0.0, 0.0)))
        self.still_since = (now if self.still_since is None else self.still_since) \
            if idle and all(abs(x) < 0.05 for x in wheel_vel) else None
        if stale:
            duty = (0.0, 0.0)
            for c in self.ctrl:
                c.reset()
            self.yaw_loop.reset()
        elif self.duty_override is not None:
            duty = self.duty_override
        else:
            v, w = self._goal_limited(dt)
            target = self.target if self.goal is None else wheel_speeds(v, w, self.radius)
            if yaw_rate is not None and (v, w) != (0.0, 0.0):
                target = wheel_speeds(v, self.yaw_loop.update(w, yaw_rate, dt, self.saturated), self.radius)
            else:                         # holding still: the next move starts afresh (a docked train's turn left
                self.yaw_loop.reset()     # 0.5-1 rad/s in it, different on each robot: they steered apart after)
            duty = tuple(c.update(t, m, dt) for c, t, m in zip(self.ctrl, target, wheel_vel))
        self.wheel_target = (0.0, 0.0) if stale or self.duty_override is not None else tuple(target)   # (tests, logs)
        self.saturated = max(abs(x) for x in duty) >= 1.0
        self.odom.update(wheel_pos[0], wheel_pos[1], dt, yaw_rate)
        self._publish(stamp, wheel_pos, wheel_vel, gate_deg, hook_deg)
        return duty

    def _publish(self, stamp, wheel_pos, wheel_vel, gate_deg, hook_deg):
        js = JointState()
        js.header.stamp = stamp
        js.name = ['wheel_left_joint', 'wheel_right_joint']
        js.position, js.velocity = list(wheel_pos), list(wheel_vel)
        for name, deg in (('gate_joint', gate_deg if self.has_gate else None), ('hook_joint', hook_deg if self.has_hook else None)):
            if deg is not None:
                js.name.append(name)
                js.position.append(math.radians(deg))
                js.velocity.append(0.0)
        self.pub_js.publish(js)
        o = self.odom
        q = quaternion_from_rpy(0.0, 0.0, o.yaw)
        msg = Odometry()
        msg.header.stamp, msg.header.frame_id = stamp, frame(self.robot, 'odom')
        msg.child_frame_id = frame(self.robot, 'base_link')
        p = msg.pose.pose
        p.position.x, p.position.y = o.x, o.y
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = q
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = o.v, o.w
        for i, var in ((0, 1e-3), (7, 1e-3), (14, 1e6), (21, 1e6), (28, 1e6), (35, 5e-3)):
            msg.pose.covariance[i] = var
        self.pub_odom.publish(msg)
        self.tf.sendTransform(transform(stamp, msg.header.frame_id, msg.child_frame_id, (o.x, o.y, 0.0), q))
