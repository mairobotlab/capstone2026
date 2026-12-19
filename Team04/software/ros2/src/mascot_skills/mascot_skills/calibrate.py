"""Bring-up calibration of one robot's gyro scale, wheel sizes and camera mount: the same code on the robot and in the
simulator (gyro, wheels).

    ros2 run mascot_skills calibrate --ros-args -p robot:=head -p what:=gyro      (or wheels, camera)

Run it on the robot as it starts (its robot.yaml without calibration values) and put what it prints into
mascot_robot/config/robot.yaml.

gyro: turns on the spot, measured by the lidar. Stand still (the gyro's bias), take a scan, turn `turns` times round
by the gyro, stand still again (the bias after), take a scan; matching the two scans gives how far the robot really went
past the whole turns. Then the same the other way round, which cancels the bias left over. The room needs some shape
within the lidar's reach (not a round one); nothing may move in it meanwhile. Gives gyro_scale: the gyro reads
(1 + gyro_scale) x the true rate (an MPU-6050: up to +-3 %); and imu_rest_deg, the accelerometer's pitch and roll
standing still on the floor (for mascot_perception's objects node: the camera's tilt is measured against it), so do it
on a flat floor. It refuses (run it again) when gyro readings went missing
(a busy computer), the robot was not still when it had to be, a match was poor, or the two ways disagree by more
than max_disagree_pct.

wheels: on a flat floor without seams (a robot that catches a skid on a tile's lip slips a wheel). It creeps 20 mm
forward (the gearboxes' play taken up: an encoder on the motor reads it) and stops: mark the floor at a point of the
robot (within mark_s). Then a straight run of distance_m, the heading held by the gyro. Measure how far that point
went with a tape and send it:
    ros2 topic pub --once /<robot>/calibrate/measured_m std_msgs/msg/Float64 "{data: 0.987}"
The mean wheel size from the tape, the two wheels' ratio from the run itself (both covered the same ground, less the
little the heading turned). Gives wheel_radius_left and wheel_radius_right (m).

camera: the camera's mount against the CAD (mount_rpy_deg, deg), the camera's intrinsics calibrated first
(camera_info_url). Standing on a flat floor, an AprilTag 36h11 (floor_tag: its id, floor_tag_m: its printed black
square's side) lying flat 0.3-0.6 m ahead in view gives the roll and pitch (tags.floor_tilt); docked behind its leader
(leader:=head or chest), the leader's rear tag 150 mm ahead gives the yaw (tags.docked_yaw; roll_deg, pitch_deg from
a floor run). HEAD has nothing docked ahead: its yaw stays 0. The median over camera_s of frames; nothing moves.
"""
import bisect
import json
import math
import threading
import time
import warnings

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from mascot_base.robot import TRACK, WHEEL_RADIUS
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from std_msgs.msg import Float64, String

GRID = 0.25                          # deg: scans resampled to this before they are matched


def resample(scan):
    """A LaserScan's ranges on a fixed grid of GRID deg from -180 (nearest ray; inf and NaN kept as NaN)."""
    r = np.array(scan.ranges, float)
    r[~np.isfinite(r)] = np.nan
    a = np.radians(np.arange(-180.0, 180.0, GRID))
    k = np.round(((a - scan.angle_min) % (2 * math.pi)) / scan.angle_increment).astype(int) % len(r)
    return r[k]


def match(a, b, search_deg=30.0):
    """How far (deg) the robot turned from scan a to scan b, both still, within +-search_deg: scan b(phi) is scan
    a(phi + turned). The shift with the least mean squared difference of the rays both see (each clipped at 0.2 m: a
    ray that grazes an edge is not a mismatch of the room), refined by a parabola through its neighbours."""
    n = int(round(search_deg / GRID))
    shifts = np.arange(-n, n + 1)
    cost = []
    for s in shifts:
        d = b - np.roll(a, -s)
        d = d[np.isfinite(d)]
        cost.append(np.mean(np.minimum(d * d, 0.04)) if len(d) > 0.3 * len(a) else np.inf)
    cost = np.array(cost)
    i = int(np.argmin(cost))
    frac = 0.0
    if 0 < i < len(cost) - 1 and np.all(np.isfinite(cost[i - 1:i + 2])):
        den = cost[i - 1] - 2 * cost[i] + cost[i + 1]
        frac = 0.5 * (cost[i - 1] - cost[i + 1]) / den if den > 0 else 0.0
    return float((shifts[i] + frac) * GRID), float(cost[i])


class Calibrate(Node):
    def __init__(self):
        super().__init__('calibrate')
        for k, v in dict(robot='head', what='gyro', turns=2, turn_rate=0.6, still_s=3.0, distance_m=1.0, speed=0.08,
                         max_disagree_pct=0.5, mark_s=10.0, floor_tag=0, floor_tag_m=0.06, leader='', camera_s=5.0,
                         roll_deg=float('nan'), pitch_deg=float('nan')).items():
            self.declare_parameter(k, v)
        self.P = lambda k: self.get_parameter(k).value
        r = self.robot = self.P('robot')
        self.lock = threading.Lock()
        self.imu, self.scans, self.wheels, self.measured = [], [], None, None     # imu: (stamp, integral, rate)
        self.acc = []                                         # (stamp, x, y, z)
        self.create_subscription(Imu, f'/{r}/imu', self._imu, 1000)
        self.create_subscription(LaserScan, f'/{r}/scan', self._scan, 5)
        self.create_subscription(JointState, f'/{r}/joint_states', self._joints, 20)
        self.create_subscription(Float64, f'/{r}/calibrate/measured_m', lambda m: setattr(self, 'measured', m.data), 1)
        self.cmd = self.create_publisher(Twist, f'/{r}/cmd_vel', 10)
        self.out = self.create_publisher(String, f'/{r}/calibrate/result', 1)
        self.status = self.create_publisher(String, f'/{r}/calibrate/status', 10)   # mark, measure: what to do now

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _imu(self, m):
        t, z = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.angular_velocity.z
        with self.lock:                                        # the running integral: nothing is summed twice
            self.imu.append((t, self.imu[-1][1] + z * (t - self.imu[-1][0]) if self.imu else 0.0, z))
            self.acc.append((t, m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z))

    def _scan(self, m):
        with self.lock:
            self.scans.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, resample(m)))
            del self.scans[:-20]

    def _joints(self, m):
        p = dict(zip(m.name, m.position))
        if 'wheel_left_joint' in p:
            self.wheels = (p['wheel_left_joint'], p['wheel_right_joint'])

    def drive(self, v, w, seconds=None, until=None):
        """Send (v, w) at 20 Hz for seconds (sim time) or until until() is true."""
        end = None if seconds is None else self.now() + seconds
        while rclpy.ok() and (end is None or self.now() < end) and not (until and until()):
            t = Twist()
            t.linear.x, t.angular.z = float(v), float(w)
            self.cmd.publish(t)
            time.sleep(0.02)

    def still(self):
        """Stand still_s: (the gyro's mean rate, the median of the scans taken meanwhile, the time it ended)."""
        t0 = self.now() + 1.5                                    # settled (a gearbox's play settles for ~1 s)
        self.drive(0.0, 0.0, self.P('still_s') + 1.5)
        t1 = self.now()
        with self.lock:
            z = [w for t, _, w in self.imu if t0 <= t < t1]
            s = [r for t, r in self.scans if t0 <= t < t1]
        if len(z) < 10 or len(s) < 3:
            raise RuntimeError(f'too few readings standing still ({len(z)} gyro, {len(s)} scans): is the robot running?')
        h = len(z) // 2
        if abs(np.mean(z[:h]) - np.mean(z[h:])) > math.radians(0.1):
            raise RuntimeError('the robot was not still (its gyro changed over the pause): is anything pushing it?')
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', RuntimeWarning)        # rays with no return in any scan stay NaN
            return float(np.mean(z)), np.nanmedian(np.array(s), axis=0), t1

    def rest_tilt(self, t0, t1):
        """The accelerometer's (pitch + nose down, roll + left up) in deg, averaged over [t0, t1)."""
        with self.lock:
            a = [q[1:] for q in self.acc if t0 <= q[0] < t1]
        x, y, z = (float(np.mean([q[k] for q in a])) for k in range(3))
        return [round(math.degrees(math.atan2(-x, math.hypot(y, z))), 3), round(math.degrees(math.atan2(y, z)), 3)]

    def gyro(self):
        turns, w = int(self.P('turns')), float(self.P('turn_rate'))
        scales, log = [], self.get_logger()
        for sign in (1, -1):
            b0, a, t0 = self.still()
            if sign == 1:
                rest = self.rest_tilt(t0 - self.P('still_s'), t0)
            target = turns * 2 * math.pi
            done = lambda: self.turned(t0, b0, check=False) * sign >= target - w * 0.15   # the stop's coast, ~0.15 s
            self.drive(0.0, sign * w, until=done)
            b1, b, t1 = self.still()
            got = self.turned(t0, (b0 + b1) / 2, t1 - self.P('still_s'))   # the bias: the mean of before and after
            eps, cost = match(a, b, 45.0)
            if abs(eps) > 44.0 or math.sqrt(cost) > 0.12:                  # right: up to 81 mm; wrong: well over
                raise RuntimeError(f'the scans did not match ({eps:+.1f} deg, rms {math.sqrt(cost) * 1000:.0f} mm): a room with '
                                   'more shape, nothing moving')
            true = sign * target + math.radians(eps)
            scales.append(got / true - 1.0)
            log.info(f'turned {sign * turns} times: gyro {math.degrees(got):.2f} deg, scans {math.degrees(true):.2f} deg '
                     f'(matched {eps:+.2f} deg, rms {math.sqrt(cost) * 1000:.0f} mm), bias {math.degrees(b0):+.3f} -> '
                     f'{math.degrees(b1):+.3f} deg/s: scale {scales[-1] * 100:+.3f} %')
        if abs(scales[0] - scales[1]) * 100 > self.P('max_disagree_pct'):
            raise RuntimeError(f'the two ways disagree ({scales[0] * 100:+.3f} %, {scales[1] * 100:+.3f} %): run it again')
        return dict(gyro_scale=round(float(np.mean(scales)), 5), gyro_scale_each=[round(s, 5) for s in scales], imu_rest_deg=rest)

    def turned(self, t0, bias, t1=math.inf, check=True):
        """The gyro's angle (rad) from t0 to t1, less bias; RuntimeError if readings went missing meanwhile (check)."""
        with self.lock:
            i = bisect.bisect_left(self.imu, (t0,))
            j = bisect.bisect_left(self.imu, (t1,)) - 1
            if j <= i:
                return 0.0
            (ta, ca, _), (tb, cb, _) = self.imu[i], self.imu[j]
            gap, at = max((self.imu[k + 1][0] - self.imu[k][0], self.imu[k][0]) for k in range(i, j)) if check else (0.0, 0.0)
        if gap > 0.05:
            raise RuntimeError(f'gyro readings went missing ({gap:.2f} s at {at - ta:.2f} s of {tb - ta:.2f} s): run it again')
        return cb - ca - bias * (tb - ta)

    def say(self, what, text):
        self.get_logger().info(text)
        self.status.publish(String(data=what))

    def wheels_run(self):
        v, dist = float(self.P('speed')), float(self.P('distance_m'))

        def run(d):
            """d m by the wheels, speeding up and braking at 0.1 m/s^2 to a stop there: wheels that must spin to start or
            skid to stop (a hold at once ran the robot 0.3-0.6 % further than they turned) do not measure the floor."""
            w0, t0 = self.wheels, self.now()
            left = lambda: d - (self.wheels[0] - w0[0] + self.wheels[1] - w0[1]) / 2 * WHEEL_RADIUS
            while rclpy.ok() and left() > 0.0:
                t = Twist()
                t.linear.x = max(0.01, min(v, 0.1 * (self.now() - t0), math.sqrt(2 * 0.1 * max(0.0, left()))))
                self.cmd.publish(t)
                time.sleep(0.02)
        run(0.02)                                               # the play taken up forwards
        self.drive(0.0, 0.0, 1.0)                               # stopped (a mark made while it coasts is off by mm)
        self.say('mark', f'mark the floor at a point of the robot: it runs {dist} m in {self.P("mark_s"):.0f} s')
        end = self.now() + self.P('mark_s')
        while rclpy.ok() and self.now() < end:                  # said again and again: a listener that has only just
            self.drive(0.0, 0.0, 1.0)                           # found us missed the first
            self.status.publish(String(data='mark'))
        b0, _, t0 = self.still()
        w0 = self.wheels
        run(dist)
        b1, _, t1 = self.still()
        w1 = self.wheels
        turn = self.turned(t0, (b0 + b1) / 2, t1)
        self.measured = None
        while rclpy.ok() and self.measured is None:
            self.say('measure', f'ran {dist} m by the nominal wheel size (turned {math.degrees(turn):+.2f} deg): measure how '
                                f'far the point went and publish it on /{self.robot}/calibrate/measured_m')
            time.sleep(2.0)
        dl, dr = w1[0] - w0[0], w1[1] - w0[1]                   # rad; rL dl + rR dr = 2 D, rR dr - rL dl = TRACK turn
        D = float(self.measured)
        rl, rr = (2 * D - TRACK * turn) / (2 * dl), (2 * D + TRACK * turn) / (2 * dr)
        return dict(wheel_radius_left=round(rl, 6), wheel_radius_right=round(rr, 6), measured_m=D)

    def camera(self):
        from mascot_base.robot import TAG_IDS
        from mascot_base.ros_io import rgb_of
        from mascot_perception.tags import docked_yaw, find, floor_tilt
        import cv2
        r, info, frames = self.robot, {}, []
        self.create_subscription(CameraInfo, f'/{r}/camera/camera_info',
                                 lambda m: info.update(K=np.array(m.k, float).reshape(3, 3), D=np.array(m.d, float)), 2)
        self.create_subscription(Image, f'/{r}/camera/image_raw', lambda m: frames.append(m) if len(frames) < 100 else None, 2)
        time.sleep(self.P('camera_s'))
        if not info or abs(info['K'][0, 0]) < 1.0 or not frames:
            raise RuntimeError(f'no image or no intrinsics from /{r}/camera (camera_info_url set?)')
        grays = [cv2.cvtColor(rgb_of(m), cv2.COLOR_RGB2GRAY) for m in frames]
        roll, pitch = self.P('roll_deg'), self.P('pitch_deg')
        if math.isnan(roll) or math.isnan(pitch):
            t = [floor_tilt(c, info['K'], self.P('floor_tag_m'), info['D']) for g in grays
                 for i, c in find(g, want=self.P('floor_tag')).items() if i == self.P('floor_tag')]
            t = [x for x in t if x is not None]
            if len(t) < 5:
                raise RuntimeError(f'the floor tag {self.P("floor_tag")} seen in {len(t)} of {len(grays)} frames')
            roll, pitch = (float(v) for v in np.median(t, axis=0))
        yaw, n_yaw = 0.0, 0
        if self.P('leader'):
            want = TAG_IDS[self.P('leader')]
            y = [docked_yaw(c, info['K'], roll, pitch) for g in grays for i, c in find(g, want=want).items() if i == want]
            if len(y) < 5:
                raise RuntimeError(f"{self.P('leader')}'s tag {want} seen in {len(y)} of {len(grays)} frames")
            yaw, n_yaw = float(np.median(y)), len(y)
        return dict(mount_rpy_deg=[round(roll, 3), round(pitch, 3), round(yaw, 3)], frames=len(grays), yaw_sightings=n_yaw)

    def run(self):
        if self.P('what') == 'camera':
            res = self.camera()
            self.get_logger().info(f'calibration/{self.robot}.yaml: {json.dumps(res)}')
            return res
        end = time.monotonic() + 60.0                           # the driver, the lidar and their topics up first
        while not (self.imu and self.scans and self.wheels) and time.monotonic() < end:
            time.sleep(0.1)
        if not (self.imu and self.scans and self.wheels):
            raise RuntimeError(f'no {"imu" if not self.imu else "scan" if not self.scans else "joint_states"} from {self.robot}')
        res = self.gyro() if self.P('what') == 'gyro' else self.wheels_run()
        text = json.dumps(res)
        self.get_logger().info(f'robot.yaml ({self.robot}): {text}')
        for _ in range(10):
            self.out.publish(String(data=text))
            time.sleep(0.1)
        return res


def main():
    rclpy.init()
    node = Calibrate()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        node.run()
    except (KeyboardInterrupt, RuntimeError) as e:
        node.get_logger().error(str(e) or 'stopped')
    finally:
        node.cmd.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
