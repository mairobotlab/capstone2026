"""GY-521 (MPU-6050) on the Pi's I2C bus 1 (pins 3 SDA, 5 SCL), read through lgpio.

Mounted flat with the board's X arrow pointing the robot forward, so the chip axes are the
base_link axes (x forward, y left, z up). Gyro +-500 deg/s, accelerometer +-4 g, 44 Hz
low-pass. The gyro bias is averaged over the first second while the robot stands still.
"""
import math
import struct

G = 9.80665
REG_PWR_MGMT_1, REG_SMPLRT_DIV, REG_CONFIG, REG_GYRO_CONFIG, REG_ACCEL_CONFIG, REG_DATA, REG_WHO_AM_I = 0x6B, 0x19, 0x1A, 0x1B, 0x1C, 0x3B, 0x75
GYRO_LSB_PER_DPS = 65.5          # +-500 deg/s
ACCEL_LSB_PER_G = 8192.0         # +-4 g


class Mpu6050:
    def __init__(self, bus=1, address=0x68):
        import lgpio
        self.lg = lgpio
        self.h = lgpio.i2c_open(bus, address)
        who = lgpio.i2c_read_byte_data(self.h, REG_WHO_AM_I)
        if who not in (0x68, 0x98, 0x70, 0x72):      # MPU-6050 and common compatible clones
            raise RuntimeError(f'IMU at 0x{address:02x} answered WHO_AM_I 0x{who:02x}')
        for reg, val in ((REG_PWR_MGMT_1, 0x01), (REG_SMPLRT_DIV, 4), (REG_CONFIG, 3), (REG_GYRO_CONFIG, 0x08), (REG_ACCEL_CONFIG, 0x08)):
            lgpio.i2c_write_byte_data(self.h, reg, val)
        self.bias = (0.0, 0.0, 0.0)

    def read(self):
        """(gyro rad/s xyz, accel m/s^2 xyz), bias removed."""
        n, data = self.lg.i2c_read_i2c_block_data(self.h, REG_DATA, 14)
        if n != 14:
            raise IOError('IMU read failed')
        ax, ay, az, _, gx, gy, gz = struct.unpack('>7h', bytes(data))
        g = tuple(math.radians(v / GYRO_LSB_PER_DPS) - b for v, b in zip((gx, gy, gz), self.bias))
        a = tuple(v / ACCEL_LSB_PER_G * G for v in (ax, ay, az))
        return g, a

    def close(self):
        self.lg.i2c_close(self.h)


class FakeImu:
    """PC test: yaw rate from the fake wheels, gravity on z."""

    def __init__(self, yaw_rate):
        self.yaw_rate, self.bias = yaw_rate, (0.0, 0.0, 0.0)

    def read(self):
        return (0.0, 0.0, self.yaw_rate()), (0.0, 0.0, G)

    def close(self):
        pass
