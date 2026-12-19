"""GPIO access for the robot driver: the Raspberry Pi 4's hardware, or a fake for PCs.

Both backends offer the same calls; pins are BCM numbers. On the Pi (setup_pi.sh writes config.txt and the services):
- the wheel encoders are decoded by the kernel (dtoverlay rotary-encoder, one per wheel: an absolute axis that rolls
  over), read here with one ioctl per control step. Python counting A's edges and reading B after each was late at
  speed (0.5 m/s: ~2800 edges a second per wheel, B changing 90 us after A) and counted the wrong way;
- the servo pulses come from the PWM hardware (dtoverlay pwm-2chan on GPIO 12 and 13, /sys/class/pwm; mascot-pwm.service
  exports the channels at boot): lgpio's are software-timed and jitter by tens of us, degrees on the hook, whose
  potentiometer must read it within 2.6 deg;
- the motors' and the LED's PWM stay on lgpio (software-timed: jitter in a 1 kHz duty does not matter).
"""
import fcntl
import glob
import math
import os
import struct

EVIOCGABS_X = 0x80184540            # _IOR('E', 0x40 + ABS_X, struct input_absinfo): the axis' current value
STEPS = 1 << 30                     # the overlay's steps= (setup_pi.sh): where the kernel's count rolls over
PWM_CHANNEL = {12: 0, 13: 1}        # BCM pin -> channel of PWM block (Pi 4 fe20c000.pwm / Pi 5 RP1 1f00098000.pwm)
PWM_DEVICES = ('fe20c000.pwm', '1f00098000.pwm')


def _detect_gpio_chip(chip):
    """Use the requested chip, auto-selecting Raspberry Pi 5's RP1 40-pin header chip when chip == 0."""
    if chip != 0:
        return chip
    for p in sorted(glob.glob('/sys/bus/gpio/devices/gpiochip*')):
        try:
            with open(os.path.join(p, 'of_node/compatible'), 'rb') as f:
                if b'rp1-gpio' in f.read():
                    return int(os.path.basename(p).replace('gpiochip', ''))
        except OSError:
            continue
    return chip


def unwrap(last, now, steps=STEPS):
    """The signed change from last to now of a count that rolls over at steps."""
    return (now - last + steps // 2) % steps - steps // 2


class KernelEncoder:
    """A wheel's count from the kernel's rotary-encoder input device on pin_a (found by its devicetree gpios)."""

    def __init__(self, pin_a):
        self.fd = None
        for ev in sorted(glob.glob('/sys/class/input/event*')):
            try:
                with open(os.path.join(ev, 'device/device/of_node/gpios'), 'rb') as f:
                    raw = f.read()
            except OSError:
                continue
            cells = struct.unpack(f'>{len(raw) // 4}I', raw)    # <phandle pin flags> for A, then for B
            if len(cells) >= 6 and cells[1] == pin_a:
                self.fd = os.open('/dev/input/' + os.path.basename(ev), os.O_RDONLY | os.O_NONBLOCK)
                break
        if self.fd is None:
            raise RuntimeError(f'no rotary-encoder device on GPIO {pin_a}: /boot/firmware/config.txt needs '
                               f'dtoverlay=rotary-encoder,pin_a={pin_a},... (setup_pi.sh) and a reboot; '
                               '/dev/input/event* readable (group input)')
        self.last, self.n = self._read(), 0

    def _read(self):
        return struct.unpack('6i', fcntl.ioctl(self.fd, EVIOCGABS_X, bytes(24)))[0]

    def __call__(self):
        now = self._read()
        self.n += unwrap(self.last, now)
        self.last = now
        return self.n

    def close(self):
        os.close(self.fd)


class LgpioBackend:
    """Raspberry Pi 4: lgpio (Ubuntu 22.04: sudo apt install python3-lgpio) for the motors and the LED, the kernel for
    the encoders and the servos."""

    def __init__(self, chip=0):
        import lgpio
        self.lg = lgpio
        self.h = lgpio.gpiochip_open(_detect_gpio_chip(chip))
        self.encoders = []
        chips = [c for c in glob.glob('/sys/class/pwm/pwmchip*') if os.path.realpath(c + '/device').endswith(PWM_DEVICES)]
        self.pwm_chip = chips[0] if chips else None
        self.servo_on = set()

    def output(self, pin):
        self.lg.gpio_claim_output(self.h, pin, 0)

    def pwm(self, pin, freq, duty_pct):
        self.lg.tx_pwm(self.h, pin, freq, max(0.0, min(100.0, duty_pct)))

    def servo(self, pin, pulse_us):
        """pulse_us every 20 ms (the period mascot-pwm.service set); 0 stops the pulses (the servo goes limp)."""
        if self.pwm_chip is None:
            raise RuntimeError('no PWM block at fe20c000: config.txt needs dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4')
        ch = f'{self.pwm_chip}/pwm{PWM_CHANNEL[pin]}/'
        if pulse_us > 0:
            with open(ch + 'duty_cycle', 'w') as f:
                f.write(str(int(round(pulse_us * 1000))))
        if (pulse_us > 0) != (pin in self.servo_on):
            with open(ch + 'enable', 'w') as f:
                f.write('1' if pulse_us > 0 else '0')
            self.servo_on ^= {pin}

    def encoder(self, pin_a):
        """A callable returning the wheel's signed count since start-up."""
        e = KernelEncoder(pin_a)
        self.encoders.append(e)
        return e

    def advance(self, dt):
        pass

    def close(self):
        for e in self.encoders:
            e.close()
        self.lg.gpiochip_close(self.h)


class FakeBackend:
    """No hardware: each motor turns its wheel (first-order, no-load speed at full duty) and its encoder counts whole
    steps of the angle, so the whole driver can run on a PC."""

    def __init__(self, motors, no_load_rad_s, tau=0.05):
        """motors: list of (pin_a, pin_b, enc_a, counts_per_rev)."""
        self.motors = [dict(a=a, b=b, ea=ea, cpr=cpr, w=0.0, angle=0.0) for a, b, ea, cpr in motors]
        self.no_load, self.tau = no_load_rad_s, tau
        self.duty, self.servos = {}, {}

    def output(self, pin):
        self.duty[pin] = 0.0

    def pwm(self, pin, freq, duty_pct):
        self.duty[pin] = duty_pct / 100.0

    def servo(self, pin, pulse_us):
        self.servos[pin] = pulse_us

    def encoder(self, pin_a):
        m = next(m for m in self.motors if m['ea'] == pin_a)
        return lambda: math.floor(m['angle'] / (2 * math.pi) * m['cpr'])

    def advance(self, dt):
        for m in self.motors:
            u = self.duty.get(m['a'], 0.0) - self.duty.get(m['b'], 0.0)
            m['w'] += (u * self.no_load - m['w']) * min(1.0, dt / self.tau)
            m['angle'] += m['w'] * dt

    def close(self):
        pass
