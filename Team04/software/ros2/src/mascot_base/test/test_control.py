import math

import numpy as np

from mascot_base.control import Encoder, WheelOdometry, WheelSpeedController, YawRateLoop, clamp_twist, wheel_speeds
from mascot_base.robot import MAX_SPEED, TRACK, WHEEL_NO_LOAD_RAD_S, WHEEL_RADIUS


def test_wheel_speeds_straight_and_spin():
    assert wheel_speeds(0.3, 0.0) == (0.3 / WHEEL_RADIUS, 0.3 / WHEEL_RADIUS)
    left, right = wheel_speeds(0.0, 1.0)
    assert math.isclose(right, -left) and right > 0


def test_wheel_speeds_keep_turn_radius_when_saturated():
    left, right = wheel_speeds(0.5, 3.0)
    assert max(abs(left), abs(right)) <= WHEEL_NO_LOAD_RAD_S + 1e-9
    v, w = (left + right) / 2 * WHEEL_RADIUS, (right - left) * WHEEL_RADIUS / TRACK
    assert math.isclose(v / w, 0.5 / 3.0, rel_tol=1e-9)


def test_clamp_twist():
    assert clamp_twist(9.0, 0.0)[0] == MAX_SPEED


def test_odometry_straight_and_turn():
    o = WheelOdometry()
    o.update(0.0, 0.0, 0.02)
    o.update(1.0 / WHEEL_RADIUS, 1.0 / WHEEL_RADIUS, 1.0)        # both wheels roll 1 m
    assert math.isclose(o.x, 1.0) and abs(o.y) < 1e-12 and o.yaw == 0.0
    o.reset()
    o.update(0.0, 0.0, 0.02)
    arc = math.pi / 2 * TRACK / 2 / WHEEL_RADIUS                 # spin in place by 90 deg
    o.update(-arc, arc, 1.0)
    assert math.isclose(o.yaw, math.pi / 2) and abs(o.x) < 1e-12


def test_speed_controller_tracks_first_order_motor():
    c, w, dt = WheelSpeedController(), 0.0, 0.02
    for _ in range(200):
        duty = c.update(10.0, w, dt)
        w += (duty * WHEEL_NO_LOAD_RAD_S * 0.8 - w) * dt / 0.05   # motor 20 % weaker than the model
    assert abs(w - 10.0) < 0.2


def test_a_move_after_a_hold_starts_afresh():
    c, w, x, dt = WheelSpeedController(), 0.0, 0.0, 0.02
    for k in range(200):                                  # held while pushed back 30 % of stall for 4 s
        duty = c.update(0.0, w, dt)
        w += ((duty - 0.3) * WHEEL_NO_LOAD_RAD_S - w) * dt / 0.05
        x += w * dt
    x0 = x
    for k in range(50):                                   # the push gone, now asked to roll backwards at 2 rad/s
        duty = c.update(-2.0, w, dt)
        w += (duty * WHEEL_NO_LOAD_RAD_S - w) * dt / 0.05
        x += w * dt
        assert x <= x0 + 1e-3                             # never forwards first, towards where it was held
    assert abs(w + 2.0) < 0.3


def test_zero_target_holds_against_a_push():
    c, w, x, dt = WheelSpeedController(), 0.0, 0.0, 0.02
    for k in range(500):                                  # 10 s; from 2 s on something pushes the wheel back steadily
        duty = c.update(0.0, w, dt)
        push = -0.3 if k >= 100 else 0.0                   # in duty terms: 30 % of the stall torque
        w += ((duty + push) * WHEEL_NO_LOAD_RAD_S - w) * dt / 0.05
        x += w * dt
    assert abs(x) < 0.5 and abs(duty - 0.3) < 0.05        # pushed back to within half a radian, holding with 30 % duty


def test_yaw_rate_loop_cancels_a_steady_pull():
    loop, w, dt = YawRateLoop(), 0.0, 0.02
    for _ in range(250):                                 # 5 s; the body turns 0.05 rad/s more than the wheels ask
        w += (loop.update(0.0, w, dt) + 0.05 - w) * 0.2  # wheels follow within ~0.1 s
    assert abs(w) < 1e-3


def test_odometry_heading_from_gyro():
    o = WheelOdometry()
    o.update(0.0, 0.0, 0.02)
    o.update(1.0 / WHEEL_RADIUS, 1.0 / WHEEL_RADIUS, 1.0, yaw_rate=0.1)   # wheels say straight, gyro says turning
    assert math.isclose(o.yaw, 0.1) and math.isclose(o.w, 0.1)


def test_encoder_counts_and_speed():
    e = Encoder(1050)
    k = 2 * math.pi / 1050
    for i in range(50):                     # 5 rad/s for 1 s at 50 Hz, counted in whole edges
        pos, vel = e.update(math.floor(5.0 * (i + 1) * 0.02 / k), 0.02)
    assert abs(pos - 5.0) <= k and abs(vel - 5.0) < 0.35
    assert e.update(math.floor(5.0 / k), 0.02)[1] < 5.0     # standing still: the smoothed speed decays


def test_yaw_rate_loop_does_not_wind_up_while_saturated():
    loop, w, out, dt = YawRateLoop(), 0.0, 0.0, 0.02
    for _ in range(250):                                 # 5 s asking 0.45 rad/s of a train whose motors manage 0.3
        out = loop.update(0.45, w, dt, saturated=out > 0.3)
        w += (min(out, 0.3) - w) * 0.2
    assert loop.integral < 0.2                           # without the freeze: 2.0, the limit
    for _ in range(25):                                  # 0.5 s after the command drops to zero the train has stopped
        w += (min(loop.update(0.0, w, dt), 0.3) - w) * 0.2
    assert abs(w) < 0.02


def test_a_hold_after_pushing_stops_pushing():
    c, w, x, dt = WheelSpeedController(), 0.0, 0.0, 0.02
    for k in range(100):                                  # asked to roll at 3 rad/s against something that stops it
        duty = c.update(3.0, w, dt)
        w = 0.0                                           # (a jammed neighbour in a docked train)
    for k in range(100):                                  # then asked to hold, the obstacle giving way
        duty = c.update(0.0, w, dt)
        w += (duty * WHEEL_NO_LOAD_RAD_S - w) * dt / 0.05
        x += w * dt
    assert abs(x) < 0.05 and abs(duty) < 0.05             # held where it was, not driven on by the effort built up
    c.update(np.float64(2.0), np.float64(0.0), dt)         # the bridge passes numpy numbers


def test_a_wheel_that_breaks_free_drops_its_stored_effort():
    c, w, dt = WheelSpeedController(), 0.0, 0.02
    for k in range(100):                                  # 2 s asked for 2 rad/s, stuck (a wheel caught on a lip)
        duty = c.update(2.0, 0.0, dt)
    assert duty > 0.5                                     # the effort to break free builds up
    for k in range(3):                                    # free: the load is gone and the wheel runs away
        w += (duty * WHEEL_NO_LOAD_RAD_S - w) * dt / 0.05
        duty = c.update(2.0, w, dt)
    assert duty < 0.2                                     # within a few steps the stored effort is gone


class _Node:
    """Just enough of a node for RobotIO: nothing is sent anywhere."""
    def create_subscription(self, *a):
        return None

    def create_publisher(self, *a):
        return type('P', (), {'publish': lambda self, m: None})()


def _robot_io(**kw):
    from mascot_base.ros_io import RobotIO
    t = [0.0]
    io = RobotIO(_Node(), 'head', type('B', (), {'sendTransform': lambda self, x: None})(), now=lambda: t[0], **kw)
    return io, t


def test_gyro_bias_is_re_estimated_standing_still():
    """A still robot whose gyro reads 0.2 deg/s: after a few seconds still its heading stops drifting; a push that
    turns it in one half of a window does not move the estimate, and a window moves it by ZUPT_STEP at most."""
    from mascot_base.ros_io import ZUPT_STEP
    from builtin_interfaces.msg import Time
    io, t = _robot_io()
    g, bias = np.random.default_rng(1), math.radians(0.2)

    def run(seconds):                                                 # no commands, wheels still: 50 Hz, gyro 100 Hz
        for _ in range(int(seconds * 50)):
            for _ in range(2):
                io.gyro_sample(bias + g.normal(0.0, 0.003), 0.01)
            t[0] += 0.02
            io.update(Time(), 0.02, (0.0, 0.0), (0.0, 0.0))
    run(8.0)
    y0 = io.odom.yaw
    run(10.0)
    assert abs(math.degrees(io.odom.yaw - y0)) < 0.1                  # 2 deg if the bias were left in
    io, t = _robot_io()
    io.still_since = -5.0
    for k in range(100):                                              # pushed round in the second half of a window
        io.gyro_sample(math.radians(0.2 + (0.5 if k >= 50 else 0.0)), 0.01)
    assert io.bias == 0.0
    for k in range(100):                                              # still: one window moves it by ZUPT_STEP at most
        io.gyro_sample(math.radians(0.2), 0.01)
    assert math.isclose(io.bias, ZUPT_STEP)


def test_calibration_is_applied():
    """Bring-up values: a gyro reading 3 % high and wheels 2 % / 1 % larger than nominal give true angles and
    distances."""
    io, t = _robot_io(gyro_scale=0.03, wheel_radius=(WHEEL_RADIUS * 1.02, WHEEL_RADIUS * 1.01))
    for _ in range(100):                                              # 1 s turning at 1 rad/s: gyro reads 1.03
        io.gyro_sample(1.03, 0.01)
    assert math.isclose(io.dyaw, 1.0)
    o = io.odom
    o.update(0.0, 0.0, 0.02)
    o.update(10.0, 10.0, 0.02, 0.0)
    assert math.isclose(o.x, 10.0 * WHEEL_RADIUS * 1.015)


def _drive_plant(io, t, seconds, gyro=True):
    """io's own control loop on an ideal plant (each wheel turns at the speed the base asks of it), 50 Hz; no new
    commands."""
    from builtin_interfaces.msg import Time
    pos, vel = [0.0, 0.0], [0.0, 0.0]
    for _ in range(int(seconds * 50)):
        t[0] += 0.02
        if gyro:
            io.gyro_sample((vel[1] - vel[0]) * WHEEL_RADIUS / TRACK, 0.02)
        io.update(Time(), 0.02, tuple(pos), tuple(vel))
        vel = list(io.wheel_target)
        pos = [p + x * 0.02 for p, x in zip(pos, vel)]


def test_drive_goal_stops_without_a_new_command():
    """cmd_drive: told 0.25 m/s with the end 0.10 m ahead and never told again (the agent's tick held up), the base
    still stops at the end, having raised its speed by at most the goal's accel; a turn the same, also a 180 deg one
    (its end is the same heading either way: the commanded direction tells which), and past the end it holds. (The
    command timeout made long: here no command follows at all; on the robots the agent's ticks come within it.)"""
    from std_msgs.msg import Float64MultiArray
    io, t = _robot_io(cmd_timeout=60.0)
    io._on_drive(Float64MultiArray(data=[0.0, 0.25, 0.10, 0.0, 0.0, 0.3]))
    _drive_plant(io, t, 0.02)
    assert abs(io.u) <= 0.3 * 0.02 + 1e-9                     # ramped: 0.3 m/s^2 x one 20 ms step
    _drive_plant(io, t, 3.0)
    assert abs(io.odom.x - 0.10) < 0.003 and io.u == 0.0
    for ang in (math.pi / 2, -math.pi):
        io, t = _robot_io(cmd_timeout=60.0)
        io._on_drive(Float64MultiArray(data=[1.0, math.copysign(0.5, ang), 0.0, 0.0, ang, 0.5]))
        _drive_plant(io, t, 12.0)
        err = (io.odom.yaw - ang + math.pi) % (2 * math.pi) - math.pi
        assert abs(math.degrees(err)) < 1.0, (ang, math.degrees(err))
    io, t = _robot_io(cmd_timeout=60.0)                     # already past it the way it is told: no motion
    io._on_drive(Float64MultiArray(data=[0.0, 0.25, -0.05, 0.0, 0.0, 0.3]))
    _drive_plant(io, t, 1.0)
    assert abs(io.odom.x) < 1e-9
