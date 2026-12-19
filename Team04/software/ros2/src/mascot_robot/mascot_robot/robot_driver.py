"""MASCOT robot driver on the Raspberry Pi 4.

Serves the same interface as the simulator (see mascot_base.ros_io) for one robot:
drive motors through the Cytron MDD3A, N20 Hall encoders (decoded by the kernel: mascot_robot/gpio.py), the A076-B gate/hook
servos, the hook servo's potentiometer (ADS1115, I2C: /<robot>/hook/measured), the GY-521 IMU
(I2C) and the RGB status LED. Lidar and camera run as their own nodes
(sllidar_ros2, camera_ros); see launch/robot.launch.py.

Default pins are the wiring guide's (hardware/wiring/Wiring-Assembly.html), BCM numbers.
Note that the guide's "L"/"R" are the CAD +y/-y sides: its "motor L" is the robot's
RIGHT wheel when driving forward. Parameters here always mean the robot's own sides.

Bring-up calibration (config/robot.yaml): motor and encoder direction, encoder counts
per wheel revolution, servo pulse widths for closed/open, the hook potentiometer's
readings at locked and open, the gyro's scale and the wheels' sizes (mascot_skills
calibrate).
"""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import TransformBroadcaster

from mascot_base import robot as R
from mascot_base.control import Encoder
from mascot_base.ros_io import RobotIO, imu_msg, publish_static_frames
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, Float64

from .adc import Ads1115, FakeAdc, HookPot
from .gpio import FakeBackend, LgpioBackend
from .imu import FakeImu, Mpu6050

DEFAULTS = {
    'robot': 'head',
    'gpio': 'lgpio',                     # lgpio | fake (PC test, no hardware)
    'gpio_chip': 0,
    'control_rate': 50.0,
    'cmd_timeout': 0.5,
    'pwm_frequency': 1000,
    # MDD3A: robot left = wiring "motor R" (M2), robot right = wiring "motor L" (M1). Encoder A pins: B (26, 6) is
    # named only in config.txt's rotary-encoder overlays (setup_pi.sh), which the kernel decodes; the driver finds each by A
    'left.pwm_a': 22, 'left.pwm_b': 23, 'left.enc_a': 16,
    'right.pwm_a': 17, 'right.pwm_b': 27, 'right.enc_a': 5,
    'left.motor_invert': False, 'right.motor_invert': False,
    'left.encoder_invert': False, 'right.encoder_invert': False,
    'encoder_counts_per_rev': R.ENCODER_COUNTS_PER_REV,   # A-channel rising edges per wheel turn: VERIFY on arrival
    'gate.pin': 12, 'hook.pin': 13,      # the PWM block's two channels (pwm-2chan): hardware-timed pulses
    'gate.pulse_closed_us': 1500.0, 'gate.pulse_open_us': 2500.0,     # 0 and 90 deg: CALIBRATE
    'hook.pulse_locked_us': 1500.0, 'hook.pulse_open_us': 2333.0,     # 0 and 75 deg: CALIBRATE
    'servo.auto_limp_s': 1.0,                                         # cut PWM after settling so micro servos never stall-burn (0: hold)
    'hook.pot': True,                    # the hook servo's potentiometer on an ADS1115 (mascot_robot/adc.py): docking
    'hook.pot_bus': 1, 'hook.pot_address': 0x48,   # cannot confirm a latch without it
    'hook.pot_wiper_channel': 0, 'hook.pot_ref_channel': 1,   # ref -1: no supply channel (volts, not ratiometric)
    'hook.pot_at_locked': 0.5, 'hook.pot_at_open': 0.75,      # hook/pot_raw with the hook free at 0 and 75 deg: CALIBRATE
    'led.r': 18, 'led.g': 24, 'led.b': 25,
    'imu.enabled': True,                 # GY-521 (MPU-6050) on I2C bus 1: pins 3 SDA, 5 SCL, 1 3V3, 6 GND
    'imu.bus': 1, 'imu.address': 0x68, 'imu.rate': 100.0,
    'imu.bias_seconds': 1.0,             # gyro bias averaged at start-up: keep the robot still
    'gyro_scale': 0.0,                   # the gyro reads (1 + this) x the true rate: mascot_skills calibrate what:=gyro
    'wheel_radius_left': R.WHEEL_RADIUS, 'wheel_radius_right': R.WHEEL_RADIUS,   # m, as they roll: ... what:=wheels
    'camera_pitch_deg': R.CAMERA_PITCH_DEG,
    'laser_yaw_deg': 0.0,                # the laser frame's TF yaw: keep 0 with scan_adapter, which turns the scan itself
    'hold_at_ready': True,               # at READY drive the gate and hook closed and hold them, as the simulator does
}


class Wheel:
    def __init__(self, io, pwm_a, pwm_b, enc_a, cpr, motor_invert, encoder_invert, freq):
        self.io, self.a, self.b, self.freq = io, pwm_a, pwm_b, freq
        self.msign = -1.0 if motor_invert else 1.0
        self.esign = -1 if encoder_invert else 1
        self.enc = Encoder(cpr)
        io.output(pwm_a)
        io.output(pwm_b)
        self.count = io.encoder(enc_a)
        self.pos = self.vel = 0.0

    def sample(self, dt):
        self.pos, self.vel = self.enc.update(self.esign * self.count(), dt)

    def drive(self, duty):
        """MDD3A sign-magnitude: A = PWM forward, B = PWM reverse, both low = brake."""
        d = max(-1.0, min(1.0, duty * self.msign))
        self.io.pwm(self.a, self.freq, 100.0 * d if d > 0 else 0.0)
        self.io.pwm(self.b, self.freq, -100.0 * d if d < 0 else 0.0)


class RobotDriver(Node):
    def __init__(self):
        super().__init__('robot_driver')
        P = {}
        for k, v in DEFAULTS.items():
            dyn = isinstance(v, (int, float)) and not isinstance(v, bool)
            val = self.declare_parameter(k, v, ParameterDescriptor(dynamic_typing=dyn)).value
            P[k] = type(v)(val) if dyn else val
        self.P = P
        self.robot = P['robot']
        if self.robot not in R.ROBOTS:
            raise ValueError(f'robot must be one of {R.ROBOTS}')
        self.dt = 1.0 / P['control_rate']
        cpr = P['encoder_counts_per_rev']
        if P['gpio'] == 'fake':
            self.io = FakeBackend([(P[f'{s}.pwm_a'], P[f'{s}.pwm_b'], P[f'{s}.enc_a'], cpr) for s in ('left', 'right')],
                                  R.WHEEL_NO_LOAD_RAD_S)
        else:
            self.io = LgpioBackend(P['gpio_chip'])
        self.wheels = [Wheel(self.io, P[f'{s}.pwm_a'], P[f'{s}.pwm_b'], P[f'{s}.enc_a'], cpr,
                             P[f'{s}.motor_invert'], P[f'{s}.encoder_invert'], P['pwm_frequency']) for s in ('left', 'right')]
        for c in 'rgb':
            self.io.output(P[f'led.{c}'])
        self.servo_sent = {}
        self.servo_since = {}
        self.servo_limp = {}
        self.tf = TransformBroadcaster(self)
        self.static_tf = publish_static_frames(self, [self.robot], camera_pitch_deg=P['camera_pitch_deg'], laser_yaw_deg=P['laser_yaw_deg'])
        self.rio = RobotIO(self, self.robot, self.tf, cmd_timeout=P['cmd_timeout'], gyro_scale=P['gyro_scale'],
                           wheel_radius=(P['wheel_radius_left'], P['wheel_radius_right']))
        self.led_sent = None
        self.last = self.get_clock().now()
        self.create_timer(self.dt, self._tick)
        self.imu = None
        if P['imu.enabled']:
            try:
                self.imu = FakeImu(self._fake_yaw_rate) if P['gpio'] == 'fake' else Mpu6050(P['imu.bus'], P['imu.address'])
            except Exception as e:
                self.get_logger().error(f'IMU disabled: {e}')
        self.pot = None
        if R.HAS_HOOK[self.robot] and P['hook.pot']:
            try:
                adc = FakeAdc(lambda: self.rio.hook_cmd or 0.0) if P['gpio'] == 'fake' else Ads1115(P['hook.pot_bus'], P['hook.pot_address'])
                self.pot = HookPot(adc, P['hook.pot_wiper_channel'], P['hook.pot_ref_channel'], P['hook.pot_at_locked'],
                                   P['hook.pot_at_open'], R.HOOK_OPEN_DEG)
                self.pub_pot = self.create_publisher(JointState, f'/{self.robot}/hook/measured', 10)
                self.pub_pot_raw = self.create_publisher(Float64, f'/{self.robot}/hook/pot_raw', 10)
            except Exception as e:
                self.get_logger().error(f'hook potentiometer disabled ({e}): docking to {self.robot} cannot confirm a latch')
        self.pub_ready = self.create_publisher(Bool, f'/{self.robot}/ready', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.ready = False
        if self.imu is not None:
            self.pub_imu = self.create_publisher(Imu, f'/{self.robot}/imu', 20)
            self.bias_samples = []
            self.create_timer(1.0 / P['imu.rate'], self._imu_tick)
        else:
            self._ready_timer = self.create_timer(P['imu.bias_seconds'], self._ready)
            self.get_logger().warn(f'{self.robot}: no IMU; heading from the wheels')   # (a train-mate's gyro is
            # wrong while undocked: it stands still as this robot turns, and the yaw loop would wind this robot up)
        self.get_logger().info(f'{self.robot}: gpio={P["gpio"]}, {cpr:g} counts/rev, '
                               f'gate={R.HAS_GATE[self.robot]} hook={R.HAS_HOOK[self.robot]}. '
                               'Servos stay unpowered until their first command.')

    def _fake_yaw_rate(self):
        l, r = (w.vel for w in self.wheels)
        return (r - l) * R.WHEEL_RADIUS / R.TRACK

    def _imu_tick(self):
        try:
            g, a = self.imu.read()
        except Exception as e:
            self.get_logger().warn(f'IMU read failed: {e}', throttle_duration_sec=5.0)
            return
        need = int(self.P['imu.bias_seconds'] * self.P['imu.rate'])
        if len(self.bias_samples) < need:          # still: average the gyro offset first
            self.bias_samples.append(tuple(x + b for x, b in zip(g, self.imu.bias)))
            if len(self.bias_samples) == need:
                self.imu.bias = tuple(sum(c) / need for c in zip(*self.bias_samples))
                self.get_logger().info('IMU gyro bias (rad/s): ' + ', '.join(f'{b:+.4f}' for b in self.imu.bias))
                self._ready()
            return
        self.rio.gyro_sample(g[2], 1.0 / self.P['imu.rate'])       # into the heading and the yaw-rate loop
        self.pub_imu.publish(imu_msg(self.get_clock().now().to_msg(), R.frame(self.robot, 'imu_link'), g, a))

    def _ready(self):
        """Mission-READY once the gyro's bias is known (the robot stood still): the gate and hook driven closed and held
        (the simulator holds them from the start; a docked train's hooks must hold while it turns), the LED green
        unless someone set it, and /<robot>/ready (latched) says so. Nothing else moves."""
        if self.ready:
            return
        if getattr(self, '_ready_timer', None) is not None:
            self._ready_timer.cancel()
        if self.P['hold_at_ready']:
            if self.rio.has_gate and self.rio.gate_cmd is None:
                self.rio.gate_cmd = 0.0
            if self.rio.has_hook and self.rio.hook_cmd is None:
                self.rio.hook_cmd = 0.0
        if self.rio.led == (0.0, 0.0, 0.0):
            self.rio.led = (0.0, 1.0, 0.0)
        self.ready = True
        self.pub_ready.publish(Bool(data=True))
        self.get_logger().info(f'{self.robot}: READY (gate and hook held closed)' if self.P['hold_at_ready'] else f'{self.robot}: READY')

    def _servo(self, name, deg, span_deg, us0, us1):
        """Servos get pulses only after the first command, so start-up never moves them.
        Command angle is clamped to [0, span_deg] so no bad command can exceed calibrated endpoints,
        and after servo.auto_limp_s at the target pulse, PWM is disabled to prevent stall burnout."""
        if deg is None:
            return None
        deg = max(0.0, min(float(span_deg), float(deg)))
        us = us0 + (us1 - us0) * deg / span_deg
        if self.servo_sent.get(name) != us:
            self.io.servo(self.P[f'{name}.pin'], us)
            self.servo_sent[name] = us
            self.servo_since[name] = time.monotonic()
            self.servo_limp[name] = False
        elif self.P['servo.auto_limp_s'] > 0.0 and not self.servo_limp.get(name, False):
            if time.monotonic() - self.servo_since[name] >= self.P['servo.auto_limp_s']:
                self.io.servo(self.P[f'{name}.pin'], 0.0)
                self.servo_limp[name] = True
        return deg

    def _tick(self):
        now = self.get_clock().now()
        dt = (now - self.last).nanoseconds * 1e-9 or self.dt
        self.last = now
        self.io.advance(dt)
        for w in self.wheels:
            w.sample(dt)
        rio, P = self.rio, self.P
        gate = self._servo('gate', rio.gate_cmd, R.GATE_OPEN_DEG, P['gate.pulse_closed_us'], P['gate.pulse_open_us']) if rio.has_gate else None
        hook = self._servo('hook', rio.hook_cmd, R.HOOK_OPEN_DEG, P['hook.pulse_locked_us'], P['hook.pulse_open_us']) if rio.has_hook else None
        if self.pot is not None:
            try:
                hook, raw = self.pot.read()                     # measured, not commanded: joint_states says so too
                js = JointState(name=['hook_joint'], position=[math.radians(hook)])
                js.header.stamp = now.to_msg()
                self.pub_pot.publish(js)
                self.pub_pot_raw.publish(Float64(data=raw))
            except Exception as e:
                self.get_logger().warn(f'hook potentiometer read failed: {e}', throttle_duration_sec=5.0)
        duty = rio.update(now.to_msg(), dt, tuple(w.pos for w in self.wheels), tuple(w.vel for w in self.wheels), gate, hook)
        for w, d in zip(self.wheels, duty):
            w.drive(d)
        if rio.led != self.led_sent:
            for c, v in zip('rgb', rio.led):
                self.io.pwm(P[f'led.{c}'], 200, 100.0 * max(0.0, min(1.0, v)))
            self.led_sent = rio.led

    def shutdown(self):
        for w in self.wheels:
            w.drive(0.0)
        for name in self.servo_sent:
            self.io.servo(self.P[f'{name}.pin'], 0)            # stop pulses: servo goes limp
        for c in 'rgb':
            self.io.pwm(self.P[f'led.{c}'], 200, 0.0)
        if self.imu is not None:
            self.imu.close()
        if self.pot is not None:
            self.pot.adc.close()
        self.io.close()


def main():
    rclpy.init()
    node = RobotDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):     # Ctrl-C, or a signal (systemd)
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
