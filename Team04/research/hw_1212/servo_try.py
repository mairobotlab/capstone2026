"""Servo end-point trial on a robot's Pi with mascot-robot.service STOPPED (it owns the PWM block):
    python3 - <pin> <us> [<us> ...]  < servo_try.py      (gate pin 12, hook pin 13)
Each pulse is held 1.0 s, then 0.4 s apart; at the end the pulses stop (the servo goes limp)."""
import sys
import time

from mascot_robot.gpio import LgpioBackend

pin, pulses = int(sys.argv[1]), [float(x) for x in sys.argv[2:]]
io = LgpioBackend(0)
try:
    for us in pulses:
        print(f'pin {pin}: {us:.0f} us', flush=True)
        io.servo(pin, us)
        time.sleep(1.0)
        io.servo(pin, 0)
        time.sleep(0.4)
finally:
    io.servo(pin, 0)
