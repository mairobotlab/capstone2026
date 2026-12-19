import math
import struct
import sys
import types

from mascot_robot import imu as imu_mod


def fake_lgpio(raw):
    """lgpio stand-in: an MPU-6050 whose data registers hold raw (ax, ay, az, t, gx, gy, gz)."""
    lg = types.SimpleNamespace(writes=[])
    lg.i2c_open = lambda bus, addr: 7
    lg.i2c_read_byte_data = lambda h, reg: 0x68
    lg.i2c_write_byte_data = lambda h, reg, val: lg.writes.append((reg, val))
    lg.i2c_read_i2c_block_data = lambda h, reg, n: (14, bytearray(struct.pack('>7h', *raw)))
    lg.i2c_close = lambda h: None
    return lg


def test_mpu6050_scaling_and_config(monkeypatch):
    lg = fake_lgpio((0, 0, 8192, 0, 0, 0, 655))        # 1 g on z, 10 deg/s about z
    monkeypatch.setitem(sys.modules, 'lgpio', lg)
    m = imu_mod.Mpu6050()
    assert (0x1B, 0x08) in lg.writes and (0x1C, 0x08) in lg.writes     # +-500 deg/s, +-4 g
    g, a = m.read()
    assert math.isclose(a[2], imu_mod.G) and math.isclose(g[2], math.radians(10.0), rel_tol=1e-3)
    m.bias = (0.0, 0.0, math.radians(10.0))
    assert abs(m.read()[0][2]) < 1e-9
