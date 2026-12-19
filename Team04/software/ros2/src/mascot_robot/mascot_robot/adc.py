"""The hook's angle from its servo's own potentiometer, through an ADS1115 16-bit ADC on the Pi's I2C bus 1 (address
0x48, ADDR to GND; beside the GY-521 at 0x68), read through lgpio.

Wiring: a wire from the servo's pot wiper, and the servo's supply at its connector, each through a 10k/10k divider
(the ADC runs on 3.3 V, the servo on 5 V) to AIN0 and AIN1. The reading is the wiper over the supply: a servo pushing
at stall pulls its supply down (a hook stopped on the catch), and read against the ADC's own reference that would
move the angle by degrees. What is left (its current through the shared ground wire) is part of the bound the dock
skill allows (hook_bound_deg), checked at bring-up.
"""
import math
import time

REG_CONV, REG_CONFIG = 0x00, 0x01
FSR_V = 4.096                        # PGA +-4.096 V


def config_word(channel):
    """Single-shot conversion of AIN<channel> against GND, +-4.096 V, 860 samples/s, comparator off."""
    return 1 << 15 | (4 + channel) << 12 | 1 << 9 | 1 << 8 | 7 << 5 | 3


class Ads1115:
    def __init__(self, bus=1, address=0x48):
        import lgpio
        self.lg, self.h = lgpio, lgpio.i2c_open(bus, address)

    def volts(self, channel):
        w = config_word(channel)
        self.lg.i2c_write_i2c_block_data(self.h, REG_CONFIG, [w >> 8, w & 0xFF])
        time.sleep(0.0015)                                    # one conversion at 860/s: 1.2 ms (+-10 % clock)
        n, d = self.lg.i2c_read_i2c_block_data(self.h, REG_CONV, 2)
        if n != 2:
            raise IOError('ADS1115 read failed')
        return int.from_bytes(bytes(d), 'big', signed=True) * FSR_V / 32768

    def close(self):
        self.lg.i2c_close(self.h)


class FakeAdc:
    """PC test: a pot on a 5 V supply (halved) whose wiper follows angle() between the default calibration points."""

    def __init__(self, angle, at_locked=0.5, at_open=0.75, open_deg=75.0):
        self.angle, self.at_locked, self.at_open, self.open_deg = angle, at_locked, at_open, open_deg

    def volts(self, channel):
        ratio = self.at_locked + (self.at_open - self.at_locked) * self.angle() / self.open_deg
        return 2.5 * (ratio if channel == 0 else 1.0)

    def close(self):
        pass


class HookPot:
    """Degrees (open +) mapped linearly between the two readings taken at bring-up with the hook free at locked and
    at open (at_locked, at_open: the wiper over the supply; volts with no reference channel, ref < 0)."""

    def __init__(self, adc, wiper, ref, at_locked, at_open, open_deg):
        if math.isclose(at_locked, at_open):
            raise ValueError('hook.pot_at_locked and hook.pot_at_open must differ: calibrate them')
        self.adc, self.wiper, self.ref, self.at_locked, self.at_open, self.open_deg = adc, wiper, ref, at_locked, at_open, open_deg

    def read(self):
        """(deg, raw)."""
        raw = self.adc.volts(self.wiper)
        if self.ref >= 0:
            supply = self.adc.volts(self.ref)
            if supply < 0.5:
                raise IOError(f'no servo supply on AIN{self.ref} ({supply:.2f} V)')
            raw /= supply
        return self.open_deg * (raw - self.at_locked) / (self.at_open - self.at_locked), raw
