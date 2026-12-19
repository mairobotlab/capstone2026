"""ROS node: mascot_perception.objects on one robot's lidar and camera.

    ros2 run mascot_perception objects --ros-args -p robot:=head -p "train:=[head]" -p "mount_rpy_deg:=[0.3,-0.1,0.4]"

Subscribes /<robot>/scan, odom, camera/image_raw and camera_info; publishes /<robot>/objects (mascot_interfaces/Objects
in <robot>/odom) after each camera look, camera_hz a second (the box detector costs CPU on a Pi). Lidar things are
placed with the odometry of the moment of their beams (scan_node; scans taken docked and turning are skipped), camera
detections with the odometry of the image's capture. A thing counts as looked at, for "no box colour there", only
0.25-1.0 m away, in the image and with nothing nearer in front of it.
The camera places things on the floor from how far below the horizon they show, so it needs the robot's tilt: a skid on
a tile's seam leans it 1-2 deg, and at 1 m one degree moves a floor point 0.2-0.3 m (a box seen twice, 0.3 m apart:
9 of 48 worst-case trials). An image is used only when the robot is steady (its gyro's roll and pitch rates under
rock_max_dps within 0.15 s of the capture: rocking, the accelerometer's jolts swamp gravity), with the tilt its
accelerometer then reads (0.1 deg at most against the truth), less its reading at rest on a flat floor (imu_rest_deg,
from bring-up: the board's own mounting).
"""
from collections import deque
import math

import numpy as np
import rclpy
from mascot_base.robot import CAMERA_HFOV_DEG, REST_PITCH_DEG, frame
from mascot_base.ros_io import rgb_of
from mascot_interfaces.msg import Object, Objects
from sensor_msgs.msg import CameraInfo, Image, Imu

from .boxes import detect_scaled
from .camera import FloorCamera, accel_tilt
from .objects import ObjectTable
from .scan_node import ScanCandidates


class ObjectsNode(ScanCandidates):
    def __init__(self):
        super().__init__('objects', dict(mount_rpy_deg=[0.0, 0.0, 0.0], lean_deg=REST_PITCH_DEG, camera_hz=3.0, look_min=0.25, look_max=1.0,
                                         rock_max_dps=1.0, imu_rest_deg=[REST_PITCH_DEG, 0.0], detect_scale=1.0, face_range_m=0.75,
                                         fallback_nominal_intrinsics=False))
        # face_range_m: a standing box's faces from sightings this near only (MuJoCo, the detector's bottom edge, 108
        # views each: 2 deg off at most 0.44 m from the camera, 10 at 0.59 and 0.74, 28 at 0.89, 30 at 1.04)
        self.table, self.K, self.D, self.t_last, self.yaw_last = ObjectTable(), None, None, -1e9, None
        ns = f'/{self.robot}'
        self.create_subscription(CameraInfo, f'{ns}/camera/camera_info', lambda m: (setattr(self, 'K', np.array(m.k, float).reshape(3, 3)),
                                                                                  setattr(self, 'D', np.array(m.d, float))), 2)
        self.create_subscription(Image, f'{ns}/camera/image_raw', self._image, 2)
        self.imu = deque(maxlen=300)                     # (stamp, accel x y z, gyro x y): 3 s at 100 Hz
        self.create_subscription(Imu, f'{ns}/imu', lambda m: self.imu.append(
            (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.linear_acceleration.x, m.linear_acceleration.y,
             m.linear_acceleration.z, m.angular_velocity.x, m.angular_velocity.y)), 50)
        self.pub_obj = self.create_publisher(Objects, f'{ns}/objects', 5)

    def _scan(self, m):
        pts = self.scan_points(m)
        if pts is not None:
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            yaw = self.pose_at(t)[2]
            if (len(self.P('train')) > 1 and self.yaw_last is not None
                    and abs((yaw - self.yaw_last + math.pi) % (2 * math.pi) - math.pi) > math.radians(3.0)):
                shift = self.table.reanchor(pts)              # turned docked since the last scan used: the odometry slid
                if shift is not None:
                    self.get_logger().info(f'turned: things moved {np.round(shift, 3).tolist()} m (the odometry slid)')
            self.yaw_last = yaw
            self.table.lidar(pts, self.n, t)
            self.n += 1

    def tilt_at(self, t):
        """(pitch, roll) deg of base_link to the floor at time t, or None while the robot rocks (or its IMU has a gap);
        the rest attitude (lean_deg, 0) from a robot without an IMU."""
        if not self.imu:
            return self.P('lean_deg'), 0.0
        w = [s for s in list(self.imu) if abs(s[0] - t) <= 0.15]
        if len(w) < 5 or max(max(abs(s[4]), abs(s[5])) for s in w) > math.radians(self.P('rock_max_dps')):
            return None
        rest = self.P('imu_rest_deg')
        pitch, roll = (v - r for v, r in zip(accel_tilt(*(sum(s[k] for s in w) / len(w) for k in (1, 2, 3))), rest))
        return (self.P('lean_deg') + pitch, roll) if abs(pitch) < 3.0 and abs(roll) < 3.0 else None

    def _image(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if len(self.odom) < 2 or t - self.t_last < 1.0 / self.P('camera_hz'):
            return
        K, D = self.K, self.D
        if K is None or float(K[0, 0]) <= 0.0 or float(K[1, 1]) <= 0.0:
            if not self.P('fallback_nominal_intrinsics'):
                self.get_logger().warn('camera_info has no valid intrinsics (K[0,0]==0); calibrate camera or set '
                                       'fallback_nominal_intrinsics:=true for bench tests', throttle_duration_sec=10.0)
                return
            fx = (m.width / 2.0) / math.tan(math.radians(CAMERA_HFOV_DEG / 2.0))
            K = np.array([[fx, 0.0, (m.width - 1) / 2.0], [0.0, fx, (m.height - 1) / 2.0], [0.0, 0.0, 1.0]])
            D = np.zeros(5)
            self.get_logger().warn('using nominal OV5647 intrinsics (uncalibrated camera_info)', throttle_duration_sec=30.0)
        tilt = self.tilt_at(t)
        if tilt is None:
            return                                                       # rocking: the next image
        self.t_last = t
        cam = FloorCamera(K, D, mount_rpy_deg=tuple(self.P('mount_rpy_deg')), lean_deg=tilt[0], roll_deg=tilt[1])
        rgb = rgb_of(m)
        x0, y0, h0 = self.pose_at(t)                                     # where the robot was at the capture
        c, s = math.cos(h0), math.sin(h0)
        to_odom = lambda p: (x0 + c * p[0] - s * p[1], y0 + s * p[0] + c * p[1])
        dets = [(to_odom(d['xy']), d['cls'], d['standing'], not d['uncertain'],
                 math.atan2(d['axis'][1], d['axis'][0]) + h0 if d['axis'] is not None
                 else d['face'] + h0 if d.get('face') is not None and d['range_m'] <= self.P('face_range_m') else None)
                for d in detect_scaled(rgb, cam, self.P('detect_scale'))]
        rel = {}                                                         # every thing in the robot's frame: range, bearing
        for o in self.table.t:
            dx, dy = o['xy'][0] - x0, o['xy'][1] - y0
            rel[id(o)] = (c * dx + s * dy, -s * dx + c * dy)

        def looked_at(xy):
            dx, dy = xy[0] - x0, xy[1] - y0
            p = (c * dx + s * dy, -s * dx + c * dy)
            r = math.hypot(*p)
            if not self.P('look_min') <= r <= self.P('look_max'):
                return False
            u, v = cam.pixel([[p[0], p[1], 0.03]])[0]
            if not (np.isfinite(u) and 40 <= u <= m.width - 40 and 40 <= v <= m.height - 40):
                return False
            b = math.atan2(p[1], p[0])                                   # nothing nearer in front of it (0.06 m wide)
            return not any(math.hypot(*q) < r - 0.05 and abs(math.atan2(q[1], q[0]) - b) < math.atan2(0.06, math.hypot(*q)) + 0.01
                           for q in rel.values() if math.hypot(*q) > 0.05)
        self.table.camera(dets, t, looked_at, (x0 + c * cam.c[0] - s * cam.c[1], y0 + s * cam.c[0] + c * cam.c[1]))
        out = Objects()
        out.header.stamp, out.header.frame_id = m.header.stamp, frame(self.robot, 'odom')
        for o in self.table.objects():
            ob = Object(id=o['id'], x=float(o['xy'][0]), y=float(o['xy'][1]), kind=o['kind'], tier=int(o['tier']), standing=bool(o['standing']), yaw=float(o['yaw']),
                        confidence=float(o['confidence']), lidar_scans=min(65535, o['lidar_scans']), camera_looks=min(65535, int(o['camera_looks'])))
            ob.last_seen.sec, ob.last_seen.nanosec = int(o['last']), int((o['last'] % 1) * 1e9)
            out.objects.append(ob)
        self.pub_obj.publish(out)


def main():
    rclpy.init()
    node = ObjectsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
