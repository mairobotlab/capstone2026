"""Differential-drive kinematics, wheel-speed control and wheel odometry.

The same classes run in the simulator bridge and on the robot, so a controller
tuned in simulation sees the same loop on the hardware.
"""
import math

from .robot import ENCODER_COUNTS_PER_REV, MAX_SPEED, TRACK, WHEEL_NO_LOAD_RAD_S, WHEEL_RADIUS


def wheel_speeds(v, w, radius=(WHEEL_RADIUS, WHEEL_RADIUS), track=TRACK):
    """Body velocity (m/s, rad/s) -> (left, right) wheel speeds in rad/s, for wheels of radius (left, right).

    If a wheel would exceed the no-load speed, both are scaled down so the
    turning radius is kept.
    """
    left = (v - w * track / 2) / radius[0]
    right = (v + w * track / 2) / radius[1]
    peak = max(abs(left), abs(right))
    if peak > WHEEL_NO_LOAD_RAD_S:
        left *= WHEEL_NO_LOAD_RAD_S / peak
        right *= WHEEL_NO_LOAD_RAD_S / peak
    return left, right


class Encoder:
    """Wheel angle and speed as the robot measures them: whole edge counts, and the speed from the count
    change over the control period, lightly smoothed. The simulator feeds it counts from the true angle."""

    def __init__(self, counts_per_rev=ENCODER_COUNTS_PER_REV):
        self.rad_per_count = 2 * math.pi / counts_per_rev
        self.pos = self.vel = 0.0

    def update(self, count, dt):
        pos = count * self.rad_per_count
        v = (pos - self.pos) / dt if dt > 0 else 0.0
        self.vel += (v - self.vel) * 0.5
        self.pos = pos
        return pos, self.vel


class WheelSpeedController:
    """Feed-forward + PI on one wheel's speed. Output: motor duty -1..1. A zero target holds the wheel where it is:
    the integral of the speed error is the distance it was pushed, so it pushes back (a leader holding still while
    its follower docks, pulls or undocks). Only a stale command lets the wheels go (RobotIO). A move after a hold, a
    hold after a move, and a reversal start afresh: the held distance would first drive the wheel back where it was
    held (an undocking follower rolled 3-4 mm towards its leader before backing away), and the effort a move had
    built up would go on pushing through the hold (a docked train stopped against a jammed member crept on 5 mm).
    A moving wheel that runs well past its target has lost what held it back, and the effort built up against that
    goes too: a docked train stuck turning on a tile lip broke free with 90 % duty stored in every wheel and spun at
    up to 1.4 rad/s for 0.2 s (commanded 0.07), bending 2.4 deg at a dock and drawing it 15.7 mm."""

    def __init__(self, kp=0.04, ki=0.6, no_load=WHEEL_NO_LOAD_RAD_S):
        self.kp, self.ki, self.no_load = kp, ki, no_load
        self.integral, self.last = 0.0, 0.0

    def reset(self):
        self.integral, self.last = 0.0, 0.0

    def update(self, target, measured, dt):
        target, measured = float(target), float(measured)  # numpy's bools do not subtract
        if (target > 0) - (target < 0) != (self.last > 0) - (self.last < 0):
            self.integral = 0.0
        elif target != 0.0 and (measured - target) * (1 if target > 0 else -1) > 1.0 + 0.3 * abs(target):
            self.integral = min(self.integral, 0.0) if target > 0 else max(self.integral, 0.0)     # broke free
        self.last = target
        err = target - measured
        duty = target / self.no_load + self.kp * err + self.ki * self.integral
        if -1.0 < duty < 1.0 or (duty >= 1.0 and err < 0) or (duty <= -1.0 and err > 0):
            self.integral += err * dt                      # anti-windup: freeze while saturated
        return max(-1.0, min(1.0, duty))


class YawRateLoop:
    """PI on the body yaw rate measured by the gyro. Returns the yaw rate to ask of the wheels so the robot turns
    at the commanded rate although its wheels slip or a skid drags it round (the diagonal skids pull a single
    robot to the left in simulation; a docked train scrubs its wheels sideways). While the motors are saturated
    the integral does not grow further: a docked train turning as fast as its motors allow had wound it to the
    limit, and kept turning ~5 deg after its command had stopped and reversed."""

    def __init__(self, kp=0.5, ki=4.0, limit=2.0):
        self.kp, self.ki, self.limit = kp, ki, limit      # limit: largest correction from the integral, rad/s
        self.integral = 0.0

    def reset(self):
        self.integral = 0.0

    def update(self, w_cmd, w_meas, dt, saturated=False):
        err = w_cmd - w_meas
        if not (saturated and err * self.integral > 0):
            self.integral = max(-self.limit, min(self.limit, self.integral + self.ki * err * dt))
        return w_cmd + self.kp * err + self.integral


class WheelOdometry:
    """Integrates wheel angles (rad, forward positive) into a planar pose, for wheels of radius (left, right). With a
    gyro yaw rate the heading comes from the gyro, which slipping or scrubbing wheels do not fool."""

    def __init__(self, radius=(WHEEL_RADIUS, WHEEL_RADIUS), track=TRACK):
        self.radius, self.track = radius, track
        self.x = self.y = self.yaw = 0.0
        self.v = self.w = 0.0
        self._last = None

    def reset(self):
        self.x = self.y = self.yaw = 0.0
        self.v = self.w = 0.0
        self._last = None

    def update(self, left_angle, right_angle, dt, yaw_rate=None):
        if self._last is None or dt <= 0:
            self._last = (left_angle, right_angle)
            return
        dl = (left_angle - self._last[0]) * self.radius[0]
        dr = (right_angle - self._last[1]) * self.radius[1]
        self._last = (left_angle, right_angle)
        ds, dyaw = (dl + dr) / 2, (dr - dl) / self.track if yaw_rate is None else yaw_rate * dt
        self.x += ds * math.cos(self.yaw + dyaw / 2)
        self.y += ds * math.sin(self.yaw + dyaw / 2)
        self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))
        self.v, self.w = ds / dt, dyaw / dt


def clamp_twist(v, w):
    """Limit a commanded twist to what the drive can do."""
    v = max(-MAX_SPEED, min(MAX_SPEED, v))
    w_max = 2 * MAX_SPEED / TRACK
    return v, max(-w_max, min(w_max, w))
