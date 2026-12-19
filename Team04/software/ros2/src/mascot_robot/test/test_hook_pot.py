import math
import sys
import types

from mascot_robot import adc


def test_config_words():
    assert adc.config_word(0) == 0xC3E3 and adc.config_word(1) == 0xD3E3     # AIN0/AIN1 vs GND, 4.096 V, 860/s, single shot


def test_ads1115_reads_signed_volts(monkeypatch):
    lg = types.SimpleNamespace(writes=[])
    lg.i2c_open = lambda bus, addr: 3
    lg.i2c_write_i2c_block_data = lambda h, reg, data: lg.writes.append((reg, list(data)))
    lg.i2c_read_i2c_block_data = lambda h, reg, n: (2, bytearray((0x40, 0x00)))    # 16384: half of 4.096 V
    monkeypatch.setitem(sys.modules, 'lgpio', lg)
    a = adc.Ads1115()
    assert math.isclose(a.volts(1), 2.048) and lg.writes == [(adc.REG_CONFIG, [0xD3, 0xE3])]


def test_pot_is_ratiometric_and_calibrated():
    angle = [0.0]
    pot = adc.HookPot(adc.FakeAdc(lambda: angle[0]), 0, 1, 0.5, 0.75, 75.0)
    assert abs(pot.read()[0]) < 1e-9
    angle[0] = 75.0
    assert math.isclose(pot.read()[0], 75.0)
    sag = adc.FakeAdc(lambda: 5.0)
    sag.volts = lambda ch, v=sag.volts: 0.9 * v(ch)                  # the supply sags 10 %: the angle does not move
    assert math.isclose(adc.HookPot(sag, 0, 1, 0.5, 0.75, 75.0).read()[0], 5.0)
