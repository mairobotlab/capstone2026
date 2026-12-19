import math

from mascot_base.robot import WHEEL_NO_LOAD_RAD_S
from mascot_robot.gpio import FakeBackend
from mascot_robot.robot_driver import Wheel


def make(cpr=1050.0, motor_invert=False, encoder_invert=False):
    io = FakeBackend([(22, 23, 16, cpr)], WHEEL_NO_LOAD_RAD_S)
    return io, Wheel(io, 22, 23, 16, cpr, motor_invert, encoder_invert, 1000)


def test_forward_duty_counts_up_at_no_load_speed():
    io, w = make()
    w.drive(1.0)
    for _ in range(100):
        io.advance(0.02)
        w.sample(0.02)
    assert io.duty[22] == 1.0 and io.duty[23] == 0.0
    assert math.isclose(w.vel, WHEEL_NO_LOAD_RAD_S, rel_tol=0.02)
    assert w.pos > 0


def test_reverse_and_inversions():
    io, w = make(encoder_invert=True)
    w.drive(-0.5)
    assert io.duty[22] == 0.0 and io.duty[23] == 0.5
    for _ in range(50):
        io.advance(0.02)
        w.sample(0.02)
    assert w.pos > 0          # reverse motion read through an inverted encoder
    io, w = make(motor_invert=True)
    w.drive(0.3)
    assert io.duty[23] == 0.3


def test_kernel_count_unwraps_across_rollover():
    from mascot_robot.gpio import STEPS, unwrap
    assert unwrap(10, 15) == 5 and unwrap(15, 10) == -5
    assert unwrap(STEPS - 3, 4) == 7                # forward through the rollover
    assert unwrap(2, STEPS - 5) == -7               # backward from the start (the kernel's count starts at 0)
