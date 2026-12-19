"""Mobile + Laptop Real-Time Web Monitor & Safe Manual Control Server for MASCOT.

Runs as a lightweight ROS 2 node with an embedded stdlib ThreadingHTTPServer (zero extra pip/apt
dependencies) so ANY phone or laptop joined to the hotspot can open http://<pi-ip>:8080 to:
  - watch live MJPEG camera feed (with optional real-time box/tower/AprilTag detection overlay),
  - inspect live 360-deg LiDAR scan, detected objects, OccupancyGrid map, and per-robot health,
  - safely teleoperate a single robot or docked train via touch joystick / D-pad / WASD with
    a 0.35 s server-side dead-man timeout, smooth velocity ramping, and pinned E-STOP,
  - actuate gates, hooks, status LEDs, and Arducam B0176 motorized focus,
  - start/stop/resume autonomous missions.

Usage:
    ros2 run mascot_robot operator_web --ros-args -p default_robot:=head -p port:=8080
    ros2 run mascot_robot operator_web --ros-args -p "robots:=[head,chest,abdomen]" -p subscribe_remote_cameras:=true
"""
from collections import deque
import http.server
import json
import math
import os
import signal
import socket
import socketserver
import threading
import time
import urllib.parse

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from mascot_base.robot import CAMERA_HFOV_DEG, GATE_OPEN_DEG, HAS_GATE, HAS_HOOK, HOOK_OPEN_DEG, REST_PITCH_DEG, TAG_IDS
from mascot_base.ros_io import rgb_of
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from std_msgs.msg import Bool, ColorRGBA, Empty, Float64, String

from .focus import VcmFocuser
from .sensor_test import annotate_vision, nominal_K, quadrant_clearances

# Safety limits aligned with physical robot safety rules (default slow cap, hard upper ceiling).
DEFAULT_V_CAP = 0.12          # m/s
DEFAULT_W_CAP = 0.50          # rad/s
HARD_MAX_V = 0.35             # m/s
HARD_MAX_W = 1.00             # rad/s
TRAIN_MAX_V = 0.15            # m/s (docked train manual cap)
TRAIN_MAX_W = 0.25            # rad/s (docked train turning torque limit)
RAMP_DV_S = 0.60              # m/s^2 smooth ramp
RAMP_DW_S = 1.80              # rad/s^2 smooth ramp
DEADMAN_TIMEOUT_S = 0.35      # stricter than robot_driver's 0.5 s timeout


PAIR_TARGETS = {'hc': ('head', 'chest'), 'ca': ('chest', 'abdomen'), 'ha': ('head', 'abdomen')}


def clamp_manual_cmd(v, w, v_cap, w_cap, is_train=False):
    """Clamp requested manual (v, w) against user slider cap and hard safety ceiling."""
    vc = min(max(0.02, float(v_cap)), TRAIN_MAX_V if is_train else HARD_MAX_V)
    wc = min(max(0.05, float(w_cap)), TRAIN_MAX_W if is_train else HARD_MAX_W)
    return max(-vc, min(vc, float(v))), max(-wc, min(wc, float(w)))


def ramp_toward(cur, target, max_step):
    delta = target - cur
    if abs(delta) <= max_step:
        return target
    return cur + math.copysign(max_step, delta)


def _rate(ts, window=3.0):
    now = time.monotonic()
    recent = [t for t in ts if now - t <= window]
    if len(recent) < 2:
        return 0.0
    return round((len(recent) - 1) / max(recent[-1] - recent[0], 1e-6), 1)


def _yaw_from_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _placeholder_jpeg(text, width=640, height=480):
    img = np.full((height, width, 3), (24, 28, 36), dtype=np.uint8)
    cv2.putText(img, text, (28, height // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (170, 185, 205), 2, cv2.LINE_AA)
    ok, buf = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
    return buf.tobytes() if ok else b''


def _render_map_png(grid_msg):
    w, h = int(grid_msg.info.width), int(grid_msg.info.height)
    if w <= 0 or h <= 0:
        return b''
    data = np.asarray(grid_msg.data, dtype=np.int8).reshape((h, w))
    # Flip vertically so +y is up in the image
    data = np.flipud(data)
    img = np.full((h, w, 3), (26, 31, 40), dtype=np.uint8)     # unknown (-1)
    img[data == 0] = (54, 65, 82)                               # free
    img[data > 50] = (235, 245, 255)                            # occupied
    ok, buf = cv2.imencode('.png', img)
    return buf.tobytes() if ok else b''


class RobotState:
    """Thread-safe rolling state cache for one robot namespace."""

    def __init__(self, name):
        self.name = name
        self.times = {k: deque(maxlen=120) for k in ('scan', 'camera', 'info', 'odom', 'imu', 'joints', 'hook', 'objects')}
        self.last_seen = 0.0
        self.ready = False
        self.odom = dict(x=0.0, y=0.0, yaw_deg=0.0, v=0.0, w=0.0)
        self.imu = dict(pitch_deg=0.0, roll_deg=0.0, gz_dps=0.0)
        self.joints = dict(wheel_l=0.0, wheel_r=0.0, gate_deg=None, hook_deg=None)
        self.hook_measured_deg = None
        self.scan_summary = {}
        self.scan_xy = []
        self.camera_meta = dict(width=0, height=0, fx=0.0, calibrated=False, encoding='')
        self.K = None
        self.D = None
        self.last_image = None
        self.last_image_t = 0.0
        self.jpeg_cache = {}
        self.objects = []


class OperatorWebNode(Node):
    def __init__(self):
        super().__init__('operator_web')
        self.robots = list(self.declare_parameter('robots', ['head', 'chest', 'abdomen']).value)
        self.default_robot = str(self.declare_parameter('default_robot', self.robots[0] if self.robots else 'head').value)
        if self.default_robot not in self.robots:
            self.robots.insert(0, self.default_robot)
        self.host = str(self.declare_parameter('host', '0.0.0.0').value)
        self.port = int(self.declare_parameter('port', 8080).value)
        self.detect_scale = float(self.declare_parameter('detect_scale', 0.5).value)
        self.mount_rpy_deg = tuple(float(x) for x in self.declare_parameter('mount_rpy_deg', [0.0, 0.0, 0.0]).value)
        self.lean_deg = float(self.declare_parameter('lean_deg', REST_PITCH_DEG).value)
        self.subscribe_remote_cameras = bool(self.declare_parameter('subscribe_remote_cameras', False).value)

        self.lock = threading.Lock()
        self._stopping = threading.Event()
        self.states = {r: RobotState(r) for r in self.robots}
        self.camera_subs = {}
        self.mission_pose = None
        self.mission_map = None
        self.mission_events = deque(maxlen=40)
        self.train_status = {}

        # Control & safety state
        self.mode = 'monitor'                       # 'monitor' | 'manual'
        self.estop = False
        self.manual_target = self.default_robot     # robot name or 'train'
        self.v_cap = DEFAULT_V_CAP
        self.w_cap = DEFAULT_W_CAP
        self.req_v = 0.0
        self.req_w = 0.0
        self.cur_v = 0.0
        self.cur_w = 0.0
        self.last_drive_t = 0.0
        self.was_driving = False

        # Optional B0176 motorized focuser (only present on Pi with camera I2C)
        self.focuser = None
        self.focus_info = dict(available=False, bus=None, value=None)
        try:
            bus = VcmFocuser.probe()
            if bus is not None:
                self.focuser = VcmFocuser(bus=bus)
                self.focus_info = dict(available=True, bus=bus, value=None)
        except Exception:
            pass

        # Publishers
        self.pub_cmd = {}
        self.pub_gate = {}
        self.pub_hook = {}
        self.pub_led = {}
        for r in self.robots:
            ns = f'/{r}'
            self.pub_cmd[r] = self.create_publisher(Twist, f'{ns}/cmd_vel', 10)
            self.pub_led[r] = self.create_publisher(ColorRGBA, f'{ns}/status_led', 10)
            if HAS_GATE.get(r, False):
                self.pub_gate[r] = self.create_publisher(Float64, f'{ns}/gate/command', 10)
            if HAS_HOOK.get(r, False):
                self.pub_hook[r] = self.create_publisher(Float64, f'{ns}/hook/command', 10)
        self.pub_mission_start = self.create_publisher(Empty, '/mission/start', 10)
        self.pub_train_stop = self.create_publisher(Empty, '/train/stop', 10)
        self.pub_train_resume = self.create_publisher(Empty, '/train/resume', 10)

        # Subscriptions (BEST_EFFORT for sensor streams: compatible with both RELIABLE & BEST_EFFORT publishers)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        try:
            from mascot_interfaces.msg import Objects, TrainStatus
        except ImportError:
            Objects = TrainStatus = None

        for r in self.robots:
            ns = f'/{r}'
            self.create_subscription(LaserScan, f'{ns}/scan', lambda m, r=r: self._on_scan(r, m), qos_profile_sensor_data)
            self.create_subscription(CameraInfo, f'{ns}/camera/camera_info', lambda m, r=r: self._on_info(r, m), qos_profile_sensor_data)
            self.create_subscription(Odometry, f'{ns}/odom', lambda m, r=r: self._on_odom(r, m), qos_profile_sensor_data)
            self.create_subscription(Imu, f'{ns}/imu', lambda m, r=r: self._on_imu(r, m), qos_profile_sensor_data)
            self.create_subscription(JointState, f'{ns}/joint_states', lambda m, r=r: self._on_joints(r, m), qos_profile_sensor_data)
            self.create_subscription(JointState, f'{ns}/hook/measured', lambda m, r=r: self._on_hook(r, m), qos_profile_sensor_data)
            self.create_subscription(Bool, f'{ns}/ready', lambda m, r=r: self._on_ready(r, m), latched)
            if Objects is not None:
                self.create_subscription(Objects, f'{ns}/objects', lambda m, r=r: self._on_objects(r, m), qos_profile_sensor_data)
            if r == self.default_robot or self.subscribe_remote_cameras:
                self._ensure_camera_sub(r)

        self.create_subscription(OccupancyGrid, '/mission/map', self._on_map, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/mission/pose', self._on_mission_pose, qos_profile_sensor_data)
        self.create_subscription(String, '/mission/event', self._on_mission_event, 20)
        if TrainStatus is not None:
            self.create_subscription(TrainStatus, '/train/status', self._on_train_status, 20)

        # 20 Hz dead-man & velocity ramp timer
        self.ctrl_dt = 0.05
        self.create_timer(self.ctrl_dt, self._control_tick)

        # Start HTTP server
        self._httpd = self._start_http_server()
        self.get_logger().info(
            f'MASCOT Operator Web ready: http://{self.host}:{self.port} '
            f'(robots={self.robots}, default={self.default_robot}, focus_vcm={self.focus_info["available"]})'
        )

    def _ensure_camera_sub(self, robot):
        if robot in self.camera_subs or robot not in self.states:
            return
        self.camera_subs[robot] = self.create_subscription(
            Image, f'/{robot}/camera/image_raw', lambda m, r=robot: self._on_image(r, m), qos_profile_sensor_data
        )

    # --- ROS Callbacks ---
    def _on_scan(self, r, m):
        now = time.monotonic()
        q = quadrant_clearances(m)
        ranges = np.asarray(m.ranges, float)
        step = max(1, len(ranges) // 240)
        idx = np.arange(0, len(ranges), step)
        rs = ranges[idx]
        angs = m.angle_min + m.angle_increment * idx
        ok = np.isfinite(rs) & (rs > 0.04) & (rs < 8.0)
        pts = np.column_stack([rs[ok] * np.cos(angs[ok]), rs[ok] * np.sin(angs[ok])])
        xy = [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in pts]
        with self.lock:
            st = self.states[r]
            st.times['scan'].append(now)
            st.last_seen = now
            st.scan_summary = q
            st.scan_xy = xy

    def _on_info(self, r, m):
        now = time.monotonic()
        K = np.array(m.k, float).reshape(3, 3)
        D = np.array(m.d, float)
        with self.lock:
            st = self.states[r]
            st.times['info'].append(now)
            st.last_seen = now
            st.K, st.D = K, D
            st.camera_meta.update(width=int(m.width), height=int(m.height), fx=round(float(K[0, 0]), 1), calibrated=float(K[0, 0]) > 0.0)

    def _on_image(self, r, m):
        now = time.monotonic()
        with self.lock:
            st = self.states[r]
            st.times['camera'].append(now)
            st.last_seen = now
            st.last_image = m
            st.last_image_t = now
            st.camera_meta.update(width=int(m.width), height=int(m.height), encoding=str(m.encoding))

    def _on_odom(self, r, m):
        now = time.monotonic()
        p = m.pose.pose
        tw = m.twist.twist
        with self.lock:
            st = self.states[r]
            st.times['odom'].append(now)
            st.last_seen = now
            st.odom = dict(
                x=round(float(p.position.x), 3),
                y=round(float(p.position.y), 3),
                yaw_deg=round(math.degrees(_yaw_from_q(p.orientation)), 1),
                v=round(float(tw.linear.x), 3),
                w=round(float(tw.angular.z), 3),
            )

    def _on_imu(self, r, m):
        now = time.monotonic()
        ax, ay, az = m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z
        pitch = math.degrees(math.atan2(-ax, math.hypot(ay, az))) if (ax or ay or az) else 0.0
        roll = math.degrees(math.atan2(ay, az)) if (ay or az) else 0.0
        with self.lock:
            st = self.states[r]
            st.times['imu'].append(now)
            st.last_seen = now
            st.imu = dict(pitch_deg=round(pitch, 2), roll_deg=round(roll, 2), gz_dps=round(math.degrees(m.angular_velocity.z), 1))

    def _on_joints(self, r, m):
        now = time.monotonic()
        pos = dict(zip(m.name, m.position))
        with self.lock:
            st = self.states[r]
            st.times['joints'].append(now)
            st.last_seen = now
            st.joints = dict(
                wheel_l=round(float(pos.get('wheel_left_joint', 0.0)), 2),
                wheel_r=round(float(pos.get('wheel_right_joint', 0.0)), 2),
                gate_deg=round(math.degrees(pos['gate_joint']), 1) if 'gate_joint' in pos else None,
                hook_deg=round(math.degrees(pos['hook_joint']), 1) if 'hook_joint' in pos else None,
            )

    def _on_hook(self, r, m):
        now = time.monotonic()
        deg = round(math.degrees(m.position[0]), 1) if m.position else None
        with self.lock:
            st = self.states[r]
            st.times['hook'].append(now)
            st.last_seen = now
            st.hook_measured_deg = deg

    def _on_ready(self, r, m):
        with self.lock:
            self.states[r].ready = bool(m.data)

    def _on_objects(self, r, m):
        now = time.monotonic()
        objs = [
            dict(id=int(o.id), x=round(float(o.x), 3), y=round(float(o.y), 3), kind=str(o.kind),
                 tier=int(o.tier), standing=bool(o.standing), conf=round(float(o.confidence), 2))
            for o in m.objects
        ]
        with self.lock:
            st = self.states[r]
            st.times['objects'].append(now)
            st.objects = objs

    def _on_map(self, m):
        with self.lock:
            self.mission_map = m

    def _on_mission_pose(self, m):
        p = m.pose
        with self.lock:
            self.mission_pose = dict(x=round(float(p.position.x), 3), y=round(float(p.position.y), 3),
                                     yaw_deg=round(math.degrees(_yaw_from_q(p.orientation)), 1))

    def _on_mission_event(self, m):
        with self.lock:
            self.mission_events.append(m.data)

    def _on_train_status(self, m):
        with self.lock:
            self.train_status[str(m.robot)] = dict(state=str(m.state), progress=round(float(m.progress), 3),
                                                   remaining=round(float(m.remaining), 3), dock_gap_mm=round(float(m.dock_gap_mm), 1))

    # --- Safe Manual Control Loop ---
    def _publish_zero_all(self):
        z = Twist()
        for pub in self.pub_cmd.values():
            pub.publish(z)

    def trigger_estop(self):
        with self.lock:
            self.estop = True
            self.mode = 'monitor'
            self.req_v = self.req_w = self.cur_v = self.cur_w = 0.0
            self.was_driving = False
        self.pub_train_stop.publish(Empty())
        self._publish_zero_all()
        self.get_logger().warn('OPERATOR E-STOP triggered')

    def clear_estop(self):
        with self.lock:
            self.estop = False
        self.pub_train_resume.publish(Empty())
        self.get_logger().info('OPERATOR E-STOP cleared (/train/resume published)')

    def _valid_target(self, target):
        return target == 'train' or target in PAIR_TARGETS or target in self.robots

    def set_mode(self, mode=None, target=None, v_cap=None, w_cap=None):
        with self.lock:
            if mode in ('monitor', 'manual'):
                if mode == 'manual' and self.estop:
                    return False, 'Clear E-STOP before entering MANUAL mode'
                if self.mode == 'manual' and mode == 'monitor':
                    self.req_v = self.req_w = 0.0
                self.mode = mode
            if target is not None and self._valid_target(target):
                self.manual_target = target
                self.req_v = self.req_w = 0.0
            if v_cap is not None:
                self.v_cap = max(0.02, min(HARD_MAX_V, float(v_cap)))
            if w_cap is not None:
                self.w_cap = max(0.05, min(HARD_MAX_W, float(w_cap)))
        return True, 'ok'

    def set_drive(self, v, w, target=None):
        now = time.monotonic()
        with self.lock:
            if self.estop:
                return False, 'E-STOP active'
            if self.mode != 'manual':
                return False, 'Switch to MANUAL mode first'
            if target is not None and self._valid_target(target):
                self.manual_target = target
            is_train = self.manual_target == 'train' or self.manual_target in PAIR_TARGETS
            cv, cw = clamp_manual_cmd(v, w, self.v_cap, self.w_cap, is_train=is_train)
            self.req_v, self.req_w = cv, cw
            self.last_drive_t = now
        return True, dict(v=round(cv, 3), w=round(cw, 3), target=self.manual_target)

    def _control_tick(self):
        now = time.monotonic()
        with self.lock:
            if self.estop or self.mode != 'manual':
                need_stop = self.was_driving or self.cur_v != 0.0 or self.cur_w != 0.0
                self.req_v = self.req_w = self.cur_v = self.cur_w = 0.0
                self.was_driving = False
                if need_stop:
                    self._publish_zero_all()
                return
            timed_out = (now - self.last_drive_t) > DEADMAN_TIMEOUT_S
            tv, tw = (0.0, 0.0) if timed_out else (self.req_v, self.req_w)
            self.cur_v = ramp_toward(self.cur_v, tv, RAMP_DV_S * self.ctrl_dt)
            self.cur_w = ramp_toward(self.cur_w, tw, RAMP_DW_S * self.ctrl_dt)
            active = abs(self.cur_v) > 1e-4 or abs(self.cur_w) > 1e-4 or not timed_out
            target = self.manual_target
            v_out, w_out = self.cur_v, self.cur_w
            was = self.was_driving
            self.was_driving = active

        if active:
            msg = Twist()
            msg.linear.x, msg.angular.z = float(v_out), float(w_out)
            if target == 'train':
                targets = self.robots
            elif target in PAIR_TARGETS:
                targets = [r for r in PAIR_TARGETS[target] if r in self.pub_cmd]
            else:
                targets = [target] if target in self.pub_cmd else []
            for r in targets:
                self.pub_cmd[r].publish(msg)
        elif was:
            self._publish_zero_all()

    def command_servo(self, robot, kind, deg):
        with self.lock:
            if self.estop:
                return False, 'E-STOP active'
        if kind == 'gate' and robot in self.pub_gate:
            val = max(0.0, min(GATE_OPEN_DEG, float(deg)))
            self.pub_gate[robot].publish(Float64(data=val))
            return True, dict(robot=robot, kind=kind, deg=val)
        if kind == 'hook' and robot in self.pub_hook:
            val = max(0.0, min(HOOK_OPEN_DEG, float(deg)))
            self.pub_hook[robot].publish(Float64(data=val))
            return True, dict(robot=robot, kind=kind, deg=val)
        return False, f'{robot} has no {kind} servo'

    def command_led(self, robot, r_val, g_val, b_val):
        if robot not in self.pub_led:
            return False, f'unknown robot {robot}'
        msg = ColorRGBA(r=float(r_val), g=float(g_val), b=float(b_val), a=1.0)
        self.pub_led[robot].publish(msg)
        return True, 'ok'

    def command_focus(self, value):
        if self.focuser is None:
            return False, 'Arducam B0176 VCM not detected on this machine'
        try:
            v = self.focuser.set(int(value))
            self.focus_info['value'] = v
            return True, dict(value=v, bus=self.focuser.bus)
        except Exception as e:
            return False, str(e)

    def start_mission(self):
        with self.lock:
            if self.estop:
                return False, 'Clear E-STOP first'
            self.mode = 'monitor'
            self.req_v = self.req_w = 0.0
        self.pub_mission_start.publish(Empty())
        return True, 'Mission start published (/mission/start)'

    def start_dock(self, kind, leader, follower):
        with self.lock:
            if self.estop:
                return False, 'Clear E-STOP first'
            self.mode = 'monitor'
            self.req_v = self.req_w = 0.0
        try:
            from mascot_interfaces.action import Dock, Undock
        except Exception as e:
            return False, f'mascot_interfaces unavailable: {e}'
        act_type = Undock if kind == 'undock' else Dock
        topic = f'/{follower}/{"undock" if kind == "undock" else "dock"}'
        clients = getattr(self, '_dock_clients', None)
        if clients is None:
            clients = self._dock_clients = {}
        if topic not in clients:
            clients[topic] = ActionClient(self, act_type, topic)
        client = clients[topic]
        if not client.wait_for_server(timeout_sec=1.5):
            return False, f'{topic} server not ready'
        goal = act_type.Goal(leader=str(leader), follower=str(follower))
        fut = client.send_goal_async(goal)
        label = f'{kind} {follower}->{leader}'
        with self.lock:
            self.mission_events.append(f'{label}: sent')

        def _on_resp(f):
            gh = f.result()
            if not gh or not gh.accepted:
                with self.lock:
                    self.mission_events.append(f'{label}: rejected')
                return
            gh.get_result_async().add_done_callback(
                lambda rf: self._log_dock_result(label, rf)
            )
        fut.add_done_callback(_on_resp)
        return True, f'{label} started'

    def _log_dock_result(self, label, rf):
        try:
            res = rf.result().result
            msg = f'{label}: {getattr(res, "outcome", "done")}'
        except Exception as e:
            msg = f'{label}: error {e}'
        with self.lock:
            self.mission_events.append(msg)

    # --- Rendering & State API ---
    def render_camera_jpeg(self, robot, overlay=True, max_width=640, quality=65):
        if robot not in self.states:
            return _placeholder_jpeg(f'Unknown robot: {robot}')
        with self.lock:
            st = self.states[robot]
            img_msg = st.last_image
            img_t = st.last_image_t
            K, D = st.K, st.D
            sub_active = robot in self.camera_subs
            cache_key = (bool(overlay), int(max_width), int(quality))
            cached = st.jpeg_cache.get(cache_key)
            if cached is not None and cached[0] == img_t and img_msg is not None:
                return cached[1]
        if img_msg is None:
            hint = f'Waiting for /{robot}/camera/image_raw' if sub_active else f'Remote cam off ({robot}): enable in UI'
            return _placeholder_jpeg(hint)
        rgb = rgb_of(img_msg)
        dets, tags = [], {}
        if overlay:
            try:
                from mascot_perception.boxes import detect_scaled
                from mascot_perception.camera import FloorCamera
                from mascot_perception.tags import find as find_tags
                K_use = K if (K is not None and float(K[0, 0]) > 0.0) else nominal_K(img_msg.width, img_msg.height)
                D_use = D if (K is not None and float(K[0, 0]) > 0.0) else np.zeros(5)
                cam = FloorCamera(K_use, D_use, mount_rpy_deg=self.mount_rpy_deg, lean_deg=self.lean_deg)
                dets = detect_scaled(rgb, cam, self.detect_scale)
                gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
                tags = find_tags(gray, want=TAG_IDS.get(robot))
            except Exception:
                pass
            bgr = annotate_vision(rgb, dets, tags, bbox_scale=self.detect_scale)
        else:
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        h, w = bgr.shape[:2]
        if max_width > 0 and w > max_width:
            nh = max(1, int(round(h * max_width / w)))
            bgr = cv2.resize(bgr, (max_width, nh), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode('.jpg', bgr, [int(cv2.IMWRITE_JPEG_QUALITY), max(25, min(95, int(quality)))])
        data = buf.tobytes() if ok else b''
        if data:
            with self.lock:
                self.states[robot].jpeg_cache[cache_key] = (img_t, data)
        return data

    def snapshot_state(self, active_robot=None):
        now = time.monotonic()
        active = active_robot if active_robot in self.states else self.default_robot
        with self.lock:
            robots_out = {}
            for r, st in self.states.items():
                robots_out[r] = dict(
                    online=(now - st.last_seen) < 3.0 if st.last_seen > 0 else False,
                    ready=st.ready,
                    has_gate=HAS_GATE.get(r, False),
                    has_hook=HAS_HOOK.get(r, False),
                    camera_subscribed=r in self.camera_subs,
                    rates={k: _rate(v) for k, v in st.times.items()},
                    odom=dict(st.odom),
                    imu=dict(st.imu),
                    joints=dict(st.joints),
                    hook_measured_deg=st.hook_measured_deg,
                    camera=dict(st.camera_meta),
                    scan_summary=dict(st.scan_summary),
                    objects=list(st.objects),
                )
            active_scan = list(self.states[active].scan_xy)
            active_objs = list(self.states[active].objects)
            map_meta = None
            if self.mission_map is not None:
                mi = self.mission_map.info
                map_meta = dict(width=int(mi.width), height=int(mi.height), res=round(float(mi.resolution), 4),
                                ox=round(float(mi.origin.position.x), 3), oy=round(float(mi.origin.position.y), 3))
            return dict(
                hostname=socket.gethostname(),
                robots=self.robots,
                default_robot=self.default_robot,
                active_robot=active,
                mode=self.mode,
                estop=self.estop,
                manual_target=self.manual_target,
                v_cap=round(self.v_cap, 3),
                w_cap=round(self.w_cap, 3),
                cmd=dict(v=round(self.cur_v, 3), w=round(self.cur_w, 3), active=self.was_driving),
                focus=dict(self.focus_info),
                fleet=robots_out,
                scan_xy=active_scan,
                active_objects=active_objs,
                mission=dict(pose=self.mission_pose, map_meta=map_meta,
                             events=list(self.mission_events), train_status=dict(self.train_status)),
            )

    def map_png_bytes(self):
        with self.lock:
            m = self.mission_map
        return _render_map_png(m) if m is not None else b''

    # --- Embedded HTTP Server ---
    def _start_http_server(self):
        node = self
        ui_path = os.path.join(os.path.dirname(__file__), 'web_ui.html')
        with open(ui_path, 'rb') as f:
            ui_bytes = f.read()

        class Handler(http.server.BaseHTTPRequestHandler):
            protocol_version = 'HTTP/1.1'

            def log_message(self, fmt, *args):
                pass  # keep ROS stdout clean

            def _send_bytes(self, code, content_type, body):
                self.send_response(code)
                self.send_header('Content-Type', content_type)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(body)

            def _send_json(self, code, obj):
                self._send_bytes(code, 'application/json; charset=utf-8', json.dumps(obj).encode('utf-8'))

            def _read_json(self):
                n = int(self.headers.get('Content-Length', '0') or '0')
                raw = self.rfile.read(n) if n > 0 else b'{}'
                return json.loads(raw.decode('utf-8') or '{}')

            def do_GET(self):
                parsed = urllib.parse.urlparse(self.path)
                qs = urllib.parse.parse_qs(parsed.query)
                path = parsed.path
                if path in ('/', '/index.html'):
                    self._send_bytes(200, 'text/html; charset=utf-8', ui_bytes)
                elif path == '/api/state':
                    active = qs.get('robot', [node.default_robot])[0]
                    self._send_json(200, node.snapshot_state(active_robot=active))
                elif path == '/api/map.png':
                    data = node.map_png_bytes()
                    if not data:
                        self._send_bytes(204, 'image/png', b'')
                    else:
                        self._send_bytes(200, 'image/png', data)
                elif path.startswith('/api/snapshot/') and path.endswith('.jpg'):
                    robot = path[len('/api/snapshot/'):-len('.jpg')]
                    overlay = qs.get('overlay', ['1'])[0] != '0'
                    w = int(qs.get('width', ['640'])[0])
                    q = int(qs.get('quality', ['65'])[0])
                    self._send_bytes(200, 'image/jpeg', node.render_camera_jpeg(robot, overlay=overlay, max_width=w, quality=q))
                elif path.startswith('/stream/') and path.endswith('.mjpg'):
                    robot = path[len('/stream/'):-len('.mjpg')]
                    overlay = qs.get('overlay', ['1'])[0] != '0'
                    fps = max(1.0, min(15.0, float(qs.get('fps', ['6'])[0])))
                    w = int(qs.get('width', ['640'])[0])
                    q = int(qs.get('quality', ['65'])[0])
                    self.send_response(200)
                    self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                    self.send_header('Cache-Control', 'no-store')
                    self.end_headers()
                    period = 1.0 / fps
                    try:
                        while not node._stopping.is_set() and rclpy.ok():
                            t0 = time.monotonic()
                            jpg = node.render_camera_jpeg(robot, overlay=overlay, max_width=w, quality=q)
                            hdr = (f'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpg)}\r\n\r\n').encode()
                            self.wfile.write(hdr + jpg + b'\r\n')
                            self.wfile.flush()
                            dt = period - (time.monotonic() - t0)
                            if dt > 0:
                                node._stopping.wait(dt)
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass
                else:
                    self._send_json(404, dict(error='not found'))

            def do_POST(self):
                parsed = urllib.parse.urlparse(self.path)
                path = parsed.path
                try:
                    body = self._read_json()
                except Exception as e:
                    self._send_json(400, dict(ok=False, error=f'bad json: {e}'))
                    return
                if path == '/api/estop':
                    node.trigger_estop()
                    self._send_json(200, dict(ok=True, estop=True))
                elif path == '/api/resume':
                    node.clear_estop()
                    self._send_json(200, dict(ok=True, estop=False))
                elif path == '/api/mode':
                    ok, msg = node.set_mode(body.get('mode'), body.get('target'), body.get('v_cap'), body.get('w_cap'))
                    self._send_json(200 if ok else 409, dict(ok=ok, detail=msg))
                elif path == '/api/drive':
                    ok, msg = node.set_drive(body.get('v', 0.0), body.get('w', 0.0), body.get('target'))
                    self._send_json(200 if ok else 409, dict(ok=ok, detail=msg))
                elif path == '/api/servo':
                    ok, msg = node.command_servo(body.get('robot', node.default_robot), body.get('kind', ''), body.get('deg', 0.0))
                    self._send_json(200 if ok else 409, dict(ok=ok, detail=msg))
                elif path == '/api/led':
                    ok, msg = node.command_led(body.get('robot', node.default_robot), body.get('r', 0), body.get('g', 0), body.get('b', 0))
                    self._send_json(200 if ok else 400, dict(ok=ok, detail=msg))
                elif path == '/api/focus':
                    ok, msg = node.command_focus(body.get('value', 512))
                    self._send_json(200 if ok else 400, dict(ok=ok, detail=msg))
                elif path == '/api/camera/enable':
                    robot = body.get('robot', node.default_robot)
                    node._ensure_camera_sub(robot)
                    self._send_json(200, dict(ok=True, robot=robot))
                elif path == '/api/mission/start':
                    ok, msg = node.start_mission()
                    self._send_json(200 if ok else 409, dict(ok=ok, detail=msg))
                elif path == '/api/dock':
                    ok, msg = node.start_dock(body.get('kind', 'dock'), body.get('leader', 'chest'), body.get('follower', 'abdomen'))
                    self._send_json(200 if ok else 409, dict(ok=ok, detail=msg))
                else:
                    self._send_json(404, dict(ok=False, error='not found'))

        class ReusableThreadingHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
            allow_reuse_address = True
            daemon_threads = True

        srv = ReusableThreadingHTTPServer((self.host, self.port), Handler)
        self.port = srv.server_address[1]
        t = threading.Thread(target=srv.serve_forever, daemon=True)
        t.start()
        return srv

    def shutdown(self):
        self._stopping.set()
        try:
            self._publish_zero_all()
        except Exception:
            pass
        if getattr(self, '_httpd', None) is not None:
            self._httpd.shutdown()
            self._httpd.server_close()


def main(argv=None):
    rclpy.init(args=argv)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = OperatorWebNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        ex.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
