"""MuJoCo simulation of the MASCOT robots behind the same ROS 2 interface as the hardware.

One node runs the physics for every robot in the world file and serves, per robot
(/head, /chest, /abdomen), the topics of mascot_base.ros_io (cmd_vel, wheel_duty,
gate/command, hook/command, joint_states, odom, tf) plus the simulated sensors:

    scan                 sensor_msgs/LaserScan   RPLIDAR C1: 500 rays, 10 Hz, 0.05-12 m, frame <robot>/laser
    camera/image_raw     sensor_msgs/Image       Arducam B0176 view (rgb8), frame <robot>/camera_optical_frame
    camera/camera_info   sensor_msgs/CameraInfo
    imu                  sensor_msgs/Imu         GY-521: angular velocity + acceleration, 100 Hz, no orientation
    ground_truth/odom    nav_msgs/Odometry       true base_link pose in 'world' (simulation only)
    ground_truth/joint_states                    measured gate and hook angles (simulation only: joint_states
                                                 reports the commands, as the robot does, its servos having no feedback)

and globally /clock (simulation time), /sim/markers (RViz meshes) and /sim/reset
(std_srvs/Empty). The docking tags (AprilTag36h11 ID 10 on HEAD, 20 on CHEST) are
textured on the robots, so the camera sees the real tags.

What the robots would not see ideally comes from the world file (see simulation/source/worldgen.py): the camera image
passes S.camera_model (blur, gain, white balance, noise; on the GPU: camera_gpu) and arrives latency_s late; the lidar (S.lidar_ranges: noise,
15 mm steps) drops returns, has a residual yaw error, a scan field off the plane by the unit's flatness (datasheet
0-1.5 deg), and turns during a scan (each 10 ms step casts the next slice of rays); encoders give whole counts;
motors differ in strength; commands arrive with a network delay, jitter and loss; the camera may be mounted off.
A world's `stress` profile (worldgen: nominal by default, or worst) adds per robot (robot_stress): gearbox friction
(a dead band at low duty), torque ripple, battery volts, wheels off their nominal size, a gyro bias left after the
start-up estimate and its drift, servo speed; and a phone hotspot's latency spikes and outages (DelayedInbox; commands
from a robot's own node, sensors.net.local, do not cross the network). Faults: robots.<r>.faults [hook_stuck: the
hook servo does not move, drive_jam: the wheels are locked].
The hook's angle is measured as on the robot, by its servo's potentiometer through an ADC (/<r>/hook/measured,
JointState, open +; also in joint_states): calibrated at two points at bring-up (locked, open), with the residual of
that calibration, the track's nonlinearity between the two points, the shift a servo pushing at stall puts on it (its
current through the shared wires; read ratiometrically, this much is left) and the noise the motor puts on the wiper,
white and slow.
"""
import heapq
import importlib.util
import itertools
import math
import os
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from std_srvs.srv import Empty
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from mascot_base import robot as R
from mascot_base.control import Encoder
from mascot_base.ros_io import RobotIO, imu_msg, publish_static_frames


def find_sim_dir(hint=''):
    """software/simulation: the parameter, $MASCOT_SIM_DIR, or searched upwards from here."""
    for c in (hint, os.environ.get('MASCOT_SIM_DIR', '')):
        if c and (Path(c) / 'source/mascot_sim.py').exists():
            return Path(c).resolve()
    for start in (Path(__file__).resolve(), Path.cwd()):
        for p in start.parents:
            if (p / 'simulation/source/mascot_sim.py').exists():
                return p / 'simulation'
    raise RuntimeError('software/simulation not found: set the sim_dir parameter or MASCOT_SIM_DIR')


def stamp(t):
    ns = int(round(t * 1e9))              # whole: rounding the fraction alone up to 1e9 ns lost a second (2.0 -> 1.0)
    return Time(sec=ns // 1000000000, nanosec=ns % 1000000000)


STRESS = {   # what real drives, batteries, gyros and servos add, per robot (a world's `stress`: off, nominal or worst)
    'nominal': dict(friction=(0.08, 0.25), ripple=(0.02, 0.08), battery_V=(10.5, 12.6), wheel_radius_err=0.01,
                    gyro_bias_dps=0.05, gyro_walk_dps=0.002, servo_speed=(0.7, 1.2),
                    backlash_deg=(0.5, 2.0), gyro_scale_err=0.03, sag_V=(0.2, 0.5), lens_k1=(-0.2, 0.0), lens_k2=(-0.05, 0.05),
                    lens_resid=0.01, pot_offset_deg=0.3, pot_gain_err=0.01, pot_nonlin_deg=(0.0, 1.0), pot_noise_deg=(0.2, 0.5),
                    pot_load_deg=0.3, pot_drift_deg=0.1, gyro_scale_resid=0.002, wheel_radius_resid=0.002, gyro_warm_dps=0.2),
    'worst': dict(friction=(0.25, 0.25), ripple=(0.08, 0.08), battery_V=(10.5, 10.5), wheel_radius_err=0.02,
                  gyro_bias_dps=0.1, gyro_walk_dps=0.005, servo_speed=(0.7, 0.7),
                  backlash_deg=(3.0, 3.0), gyro_scale_err=0.03, sag_V=(0.6, 0.6), lens_k1=(-0.3, -0.3), lens_k2=(0.05, 0.05),
                  lens_resid=0.02, pot_offset_deg=0.6, pot_gain_err=0.02, pot_nonlin_deg=(2.5, 2.5), pot_noise_deg=(1.0, 1.0),
                  pot_load_deg=1.0, pot_drift_deg=0.3, gyro_scale_resid=0.005, wheel_radius_resid=0.005, gyro_warm_dps=0.5),
}


ROLLING = 1.0048   # the model's wheels roll this much further per turn than their 30 mm radius (MuJoCo's soft contact;
                   # cruising at 0.08 m/s, ground truth over the true wheel angle: 1.0039-1.0056 in 8 runs, off and worst):
                   # as a real tyre's, it is found by the robot's wheel calibration (mascot_skills.calibrate)


FACTORS = {                    # nominal+<factor>: a nominal robot (and world) with one group at its worst
    'battery': ('battery_V', 'sag_V'),
    'drive': ('friction', 'ripple', 'backlash', 'servo_speed'),
    'sensors': ('wheel_radius_err', 'wheel_radius_est', 'gyro_bias', 'gyro_walk', 'gyro_scale', 'gyro_scale_est', 'gyro_warm',
                'lens', 'lens_est', 'pot'),
    'seams': (), 'net': (),    # the floor's and the network's (worldgen)
}


def robot_stress(profile, seed, robot):
    """One robot's draws of a stress profile, from their own stream (world seed, robot): gearbox friction per wheel
    (share of stall torque: the dead band, and what holds a robot being pushed), torque ripple per command, battery
    volts (a 3S pack from full to nearly empty: stall torque scales with it), each wheel's size off nominal (the
    odometry and speed loop assume nominal), the gyro bias left after the start-up estimate and its drift (rad/s,
    rad/s per sqrt s), servo speed; then gearbox backlash per wheel (rad at the wheel: the encoder sits on the motor, so
    it reads the play when the drive reverses), the gyro's scale error (nominal: what a turn-table calibration leaves;
    worst: the MPU-6050's +-3 % uncalibrated), the battery's sag at full load (V), and the lens's radial distortion (k1,
    k2) with the intrinsic calibration's estimate of it (published in CameraInfo); then the hook potentiometer: the
    residual of its two-point calibration at the locked end (deg) and in its gain, the track's nonlinearity between the
    two points (deg, a half sine), its shift at stall (deg), the noise on each reading (deg) and its slow part (deg, over
    0.1 s); then the robot's own bring-up calibration of its gyro's scale and its wheels' sizes (what it believes: the
    truth above plus the residual of the calibration, mascot_skills.calibrate, and what temperature and wear add), and
    the gyro's bias drifting as the chip warms up after power-on (rad/s, reached with a 120 s time constant; the
    robot re-estimates it standing still). The scale and wheel sizes above are the parts' own (an MPU-6050 +-3 %).
    Nominal: a random robot; worst: every value at its bad end, either way; nominal+<factor> (FACTORS): a nominal robot
    with that one group as the worst one would have it."""
    base, _, one = (profile or '').partition('+')
    if one:
        return {**robot_stress(base, seed, robot), **{k: v for k, v in robot_stress('worst', seed, robot).items() if k in FACTORS[one]}}
    p = STRESS.get(profile)
    if p is None:
        return {}
    g = np.random.default_rng([int(seed), 7, R.ROBOTS.index(robot)])
    u = lambda lo, hi: round(float(g.uniform(lo, hi)), 4)
    err = [round(float(np.clip(g.normal(0.0, p['wheel_radius_err']), -2 * p['wheel_radius_err'], 2 * p['wheel_radius_err'])), 4)
           for _ in range(2)] if profile != 'worst' else [p['wheel_radius_err'] * s for s in g.choice((-1, 1), 2)]
    out = dict(friction=[u(*p['friction']) for _ in range(2)], ripple=u(*p['ripple']), battery_V=u(*p['battery_V']),
               wheel_radius_err=[float(e) for e in err],
               gyro_bias=round(float(math.radians(p['gyro_bias_dps']) * (g.normal() if profile != 'worst' else g.choice((-1, 1)))), 6),
               gyro_walk=math.radians(p['gyro_walk_dps']), servo_speed=u(*p['servo_speed']))
    # drawn after the draws above, so a world's earlier values stay as they were
    sign = lambda: float(g.choice((-1, 1))) if profile == 'worst' else float(g.uniform(-1, 1))
    k1, k2 = u(*p['lens_k1']), u(*p['lens_k2'])
    out.update(backlash=[round(math.radians(u(*p['backlash_deg'])), 5) for _ in range(2)],
               gyro_scale=round(p['gyro_scale_err'] * sign(), 5), sag_V=u(*p['sag_V']), lens=[k1, k2],
               lens_est=[round(k1 + float(g.normal(0.0, p['lens_resid'])), 4), round(k2 + float(g.normal(0.0, p['lens_resid'])), 4)])
    out.update(pot=dict(offset=round(p['pot_offset_deg'] * sign(), 3), gain=round(p['pot_gain_err'] * sign(), 4),
                        nonlin=round(u(*p['pot_nonlin_deg']) * sign(), 3), noise=u(*p['pot_noise_deg']),
                        load=round(p['pot_load_deg'] * sign(), 3), drift=p['pot_drift_deg']))
    out.update(gyro_scale_est=round(out['gyro_scale'] + p['gyro_scale_resid'] * sign(), 5),
               wheel_radius_est=[round(e + p['wheel_radius_resid'] * sign(), 5) for e in out['wheel_radius_err']],
               gyro_warm=round(math.radians(p['gyro_warm_dps']) * sign(), 6))
    return out


def qmul(a, b):
    """Hamilton product, (w, x, y, z)."""
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


Q_TURN = (0.0, 0.0, 0.0, 1.0)      # (w, x, y, z): 180 deg about z, module frame -> base_link frame


class DelayedInbox:
    """Stands in for the node when RobotIO subscribes: a command runs only after a network delay (sim time), as
    commands over Wi-Fi arrive late, jittered or not at all. Order is kept, as DDS keeps it. A phone hotspot also has
    latency spikes (spike: share of messages, spike_s: extra delay) and outages (outage_every_s apart on average,
    outage_s long): reliable DDS holds what is sent meanwhile and delivers it when the link is back. Commands to a
    robot in `local` come from a node on that robot itself and do not cross the network."""

    def __init__(self, node, bridge):
        self._node, self._b = node, bridge

    def __getattr__(self, name):
        return getattr(self._node, name)

    def create_subscription(self, msg_type, topic, callback, qos):
        b = self._b
        if topic.strip('/').split('/')[0] in b.net_local:
            return self._node.create_subscription(msg_type, topic, callback, qos)

        def late(msg):
            n = b.net
            if b.rng.random() < n['drop']:
                return
            due = b.t + max(0.0, n['latency_s'] + b.rng.normal(0.0, n['jitter_s']))
            if b.rng.random() < n['spike']:
                due += n['spike_s']
            while n['outage_every_s'] and b.next_outage <= due:  # the next outage has begun: held until it ends
                start = b.next_outage
                b.outage_end = start + n['outage_s']
                b.next_outage = start + n['outage_s'] + b.rng.exponential(n['outage_every_s'])
            if b.outage_end - n['outage_s'] <= due < b.outage_end:
                due = b.outage_end
            b.last_due = max(b.last_due, due)
            heapq.heappush(b.inbox, (b.last_due, next(b.seq), callback, msg))
        return self._node.create_subscription(msg_type, topic, late, qos)


class SimBridge(Node):
    def __init__(self):
        super().__init__('mascot_sim')

        def p(name, default):   # numbers accept int or float on the command line
            desc = ParameterDescriptor(dynamic_typing=isinstance(default, (int, float)) and not isinstance(default, bool))
            v = self.declare_parameter(name, default, desc).value
            return type(default)(v) if desc.dynamic_typing else v
        world_file = p('world', '')
        self.rtf = p('realtime_factor', 1.0)
        self.control_dt = 1.0 / p('control_rate', 50.0)
        self.cam_on = p('camera.enabled', True)
        self.cam_w, self.cam_h = p('camera.width', 1280), p('camera.height', 960)
        self.cam_dt = 1.0 / p('camera.rate', 10.0)
        self.cam_down = p('camera.down_deg', R.CAMERA_PITCH_DEG)   # CAD: 17; what-if override
        self.n_rays = p('lidar.samples', R.LIDAR_SAMPLES)
        self.lidar_dt = 1.0 / p('lidar.rate', R.LIDAR_RATE_HZ)
        self.imu_on = p('imu.enabled', True)
        self.imu_dt = 1.0 / p('imu.rate', 100.0)
        self.marker_dt = 1.0 / max(1e-3, p('markers.rate', 10.0))
        self.gt_dt = 1.0 / p('ground_truth.rate', 50.0)

        self.sub = max(1, int(round(self.control_dt / min(self.control_dt, self.imu_dt))))   # sensor steps per control step
        self.n_sec = max(1, int(round(self.lidar_dt * self.sub / self.control_dt)))         # lidar slices per scan
        sim_dir = find_sim_dir(p('sim_dir', ''))
        # software/simulation/source/mascot_sim.py, loaded by path: its name clashes with this package
        spec = importlib.util.spec_from_file_location('mascot_sim_model', sim_dir / 'source/mascot_sim.py')
        S = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(S)
        import mujoco                   # noqa: E402
        self.S, self.mj = S, mujoco
        self.settle_s = p('settle_s', 1.0)                           # see _settle
        self.lidar_noise = p('lidar.noise_std', S.LIDAR_NOISE)     # C1 datasheet (S.lidar_ranges)
        self.lidar_res = p('lidar.resolution', S.LIDAR_RES)
        S.CAMERA['down_deg'] = self.cam_down
        self.world = yaml.safe_load(Path(world_file).read_text()) if world_file else {}
        self.rng = np.random.default_rng(self.world.get('seed', 0))
        self.pot_rng = np.random.default_rng([self.world.get('seed', 0), 11])   # its own: the other draws stay as they were
        self.seq, self.inbox, self.last_due, self.cam_queue = itertools.count(), [], 0.0, []
        self._build()
        self.get_logger().info(f'world {world_file or "(default)"}: robots {self.robots}, '
                               f'{len(self.world.get("boxes", []))} boxes, sim {sim_dir}')

        self.tf = TransformBroadcaster(self)
        self.static_tf = publish_static_frames(self, self.robots, extra=self._world_to_odom(), camera_pitch_deg=self.cam_down)
        net_node = DelayedInbox(self, self) if any(self.net.values()) else self
        self.io = {r: RobotIO(net_node, r, self.tf, now=lambda: self.t, **self._calibration(r)) for r in self.robots}
        self.pub_clock = self.create_publisher(Clock, '/clock', 10)
        self.pub_markers = self.create_publisher(MarkerArray, '/sim/markers', 2)
        self.pub = {}
        for r in self.robots:
            self.pub[r] = dict(
                scan=self.create_publisher(LaserScan, f'/{r}/scan', 5),
                image=self.create_publisher(Image, f'/{r}/camera/image_raw', 2),
                info=self.create_publisher(CameraInfo, f'/{r}/camera/camera_info', 2),
                imu=self.create_publisher(Imu, f'/{r}/imu', 20) if self.imu_on else None,
                gt=self.create_publisher(Odometry, f'/{r}/ground_truth/odom', 10),
                gt_js=self.create_publisher(JointState, f'/{r}/ground_truth/joint_states', 10),
                hook=self.create_publisher(JointState, f'/{r}/hook/measured', 10) if R.HAS_HOOK[r] else None)
        self.create_service(Empty, '/sim/reset', self._on_reset)
        self.renderer = None
        if self.cam_on:
            try:
                self.renderer = mujoco.Renderer(self.m, self.cam_h, self.cam_w)
            except Exception as e:      # no OpenGL context (set MUJOCO_GL=egl or osmesa)
                self.get_logger().error(f'camera disabled, cannot render: {e}')
        self.gpu_cam = None
        if self.renderer is not None and p('camera.gpu', True):
            try:                        # the lens, blur, exposure and noise: 1 ms a frame instead of 94 (camera_gpu)
                from .camera_gpu import Camera
                self.gpu_cam = Camera(self.cam_h, self.cam_w)
            except Exception as e:      # no Warp, or no CUDA device
                self.get_logger().warn(f'camera model on the CPU: {e}')
        self.viewer = None
        if p('viewer', False):          # MuJoCo's own window on the live simulation (needs a display)
            import mujoco.viewer
            self.viewer = mujoco.viewer.launch_passive(self.m, self.d)
            self.view_next = 0.0
        self.rec = None
        rec = p('record', '')
        if rec:                         # a video (.mp4): a camera following the robots, a frame every 1/record_fps s of
            import subprocess           # sim time, piped to ffmpeg (JPEG files at 80 a second from four trials at once
            fps = p('record_fps', 20.0)  # held up the disk, and with it every node writing its log: agents stopped 20 s)
            Path(rec).parent.mkdir(parents=True, exist_ok=True)
            cam = mujoco.MjvCamera()
            cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            cam.distance, cam.elevation = p('record_distance', 1.5), -38.0
            cam.azimuth = math.degrees(self.spawn[self.robots[0]][2]) + 150.0 if self.robots else 135.0
            top = p('record_top', False)  # the whole arena from straight above, fixed (units apart: M2), and a panel
            vw, vh, panel = (720, 540, 300) if top else (960, 540, 0)   # beside it: each module moving or standing still
            seen = self.m
            if top:
                W, H = self.world.get('arena', {}).get('size', (6.0, 6.0))
                cam.distance = 1.06 * max(H / 2, W / 2 * vh / vw) / math.tan(math.radians(self.m.vis.global_.fovy) / 2)
                cam.elevation, cam.azimuth, cam.lookat[:] = -89.9, 90.0, (0.0, 0.0, 0.0)
                import copy             # chair seats and table tops see-through, what is under them in view (the
                seen = copy.deepcopy(self.m)   # video's own copy: the robots' cameras see them as they are)
                for i in range(seen.ngeom):
                    if seen.geom(i).name.endswith(('_seat', '_top')):
                        seen.geom_rgba[i, 3] = 0.25
                        if seen.geom_matid[i] >= 0:
                            seen.mat_rgba[seen.geom_matid[i], 3] = 0.25
            try:
                ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24',
                                       '-s', f'{vw + panel}x{vh}', '-r', str(fps), '-i', '-', '-c:v', 'libx264', '-preset',
                                       'veryfast', '-crf', '23', '-pix_fmt', 'yuv420p', rec], stdin=subprocess.PIPE,
                                      start_new_session=True)
                self.rec = dict(ff=ff, r=mujoco.Renderer(seen, vh, vw), cam=cam, dt=1.0 / fps, next=self.t, look=None,
                                top=top, panel=panel, last={}, still=dict.fromkeys(self.robots, 0.0),
                                since=dict.fromkeys(self.robots, 0.0))
            except OSError as e:
                self.get_logger().error(f'not recording: {e}')
        self.slog = None                # the state, to render any frame again later with any camera (11-14, off unless
        if os.environ.get('MASCOT_STATE_LOG'):   # MASCOT_STATE_LOG=<dir>): <dir>/state_<seed>.json the world (build_world
            import json                           # makes the same model), .f32 rows [t, qpos] float32, MASCOT_STATE_LOG_HZ
            pre = Path(os.environ['MASCOT_STATE_LOG']) / f"state_{self.world.get('seed', 0)}"   # (20) a second of sim time
            pre.parent.mkdir(parents=True, exist_ok=True)
            hz = float(os.environ.get('MASCOT_STATE_LOG_HZ', 20.0))
            pre.with_suffix('.json').write_text(json.dumps(dict(nq=int(self.m.nq), hz=hz, world=self.world), default=float))
            self.slog = dict(f=open(pre.with_suffix('.f32'), 'wb'), dt=1.0 / hz, next=self.t)
            self.get_logger().info(f'state log {pre}')
        self._reset_schedule()
        self.wall0, self.sim0 = time.monotonic(), self.t
        self.create_timer(0.005, self._tick)

    # ------------------------------------------------------------------ world
    def _build(self):
        S, w = self.S, self.world
        self.m, self.d, self.spawn = S.build_world(w)
        self.robots = [r for r in R.ROBOTS if r in self.spawn]
        self.n_boxes = len(w.get('boxes', []))
        self.drv = S.Driver(self.m, self.d)
        m = self.m
        sens = w.get('sensors') or {}
        cam = dict(sens.get('camera') or {})
        self.cam_latency = cam.pop('latency_s', 0.0)
        self.cam_model = cam                                   # blur, gain, wb, noise, shot: S.camera_model
        self.lidar_dropout = (sens.get('lidar') or {}).get('dropout', 0.0)
        net = sens.get('net') or {}
        self.net = {k: float(net.get(k, 0.0)) for k in ('latency_s', 'jitter_s', 'drop', 'spike', 'spike_s', 'outage_every_s', 'outage_s')}
        self.net_local = set(net.get('local', ()))
        self.dead = {r: set(v) for r, v in (sens.get('dead') or {}).items()}   # {robot: [lidar, imu]}: as on the real robots
        self.outage_end = -1.0
        self.net_due = {}                                      # _over_net: the last reading's arrival, per robot
        self.next_outage = self.rng.exponential(self.net['outage_every_s']) if self.net['outage_every_s'] else math.inf
        self.ids, self.enc, self.rays, self.scan_buf = {}, {}, {}, {}
        self.gain0, self.play, self.lens_maps = {}, {}, {}
        for r in self.robots:
            M, c = R.CAD_NAME[r], (w.get('robots') or {}).get(r, {})
            jadr = lambda j: (m.jnt_qposadr[m.joint(j).id], m.jnt_dofadr[m.joint(j).id])
            self.ids[r] = dict(
                body=m.body(M).id,
                wl=jadr(f'{M}_wheel_R'), wr=jadr(f'{M}_wheel_L'),          # robot left = CAD "R" (-y)
                gate=jadr(f'{M}_gate') if R.HAS_GATE[r] else None,
                hook=jadr(f'{M}_hook') if R.HAS_HOOK[r] else None,
                hook_act=m.actuator(f'{M}_hook').id if R.HAS_HOOK[r] else None, pot_slow=0.0,
                lidar=m.site(f'{M}_lidar').id, imu=m.site(f'{M}_imu').id, cam=f'{M}_camera',
                gyro=m.sensor(f'{M}_gyro').adr[0], acc=m.sensor(f'{M}_accel').adr[0],
                stuck_hook='hook_stuck' in c.get('faults', ()),                   # fault injection (world file)
                stress={**robot_stress(w.get('stress'), w.get('seed', 0), r), **c.get('stress', {})})
            st = self.ids[r]['stress']
            for k, (side, gain) in enumerate(zip(('R', 'L'), c.get('wheel_gain', (1.0, 1.0)))):   # (robot left, right) = CAD (R, L)
                a = m.actuator(f'{M}_drive_{side}').id
                m.actuator_gainprm[a][0] *= gain * st.get('battery_V', 11.1) / 11.1   # strength (and battery: stall torque)
                if st:                                                    # gearbox friction: the motor must beat it to turn
                    m.dof_frictionloss[m.jnt_dofadr[m.actuator_trnid[a][0]]] = st['friction'][k] * self.S.MOTOR['stall_Nm']
                if 'drive_jam' in c.get('faults', ()):                    # fault: a jammed gearbox holds the wheel
                    m.dof_frictionloss[m.jnt_dofadr[m.actuator_trnid[a][0]]] = 50 * self.S.MOTOR['stall_Nm']
            self.gain0[r] = [m.actuator_gainprm[m.actuator(f'{M}_drive_{side}').id][0] for side in ('R', 'L')]   # battery sag
            self.play[r] = [0.0, 0.0]                                     # backlash: motor side ahead of the wheel (rad)
            if st.get('lens'):                                            # the lens bends the pinhole render
                self.lens_maps[r] = self._lens_maps(st['lens'], self.ids[r]['cam'])
            if st:
                self.get_logger().info(f'{r} stress: ' + ', '.join(f'{k} {v}' for k, v in st.items()))
                for part in ('gate', 'hook'):
                    self.drv.speed[f'{M}_{part}'] = st['servo_speed']
            self.enc[r] = (Encoder(), Encoder())
            self.rays[r] = self.S.lidar_dirs(self.n_rays, c.get('lidar_yaw_error_deg', 0.0), c.get('lidar_cone_deg', 0.0))   # zero error, flatness
            self.scan_buf[r] = np.full(self.n_rays, np.inf)
            if R.HAS_GATE[r]:
                self.drv.servo(f'{M}_gate', 0)
            if R.HAS_HOOK[r]:
                self.drv.servo(f'{M}_hook', 0)
        self.mj.mj_forward(m, self.d)
        self._settle()
        self.geomgroup = np.array([1, 1, 0, 0, 0, 0], np.uint8)                   # floor/boxes/walls + robot visuals
        self.scan_k = 0
        self.last_yaw = {}
        self.t = float(self.d.time)

    def _settle(self):
        """Docked modules spawn interlocked, and in some worlds (15 of 100) their contacts push the train up to 36 mm
        and 8 deg in the first moments, which the wheels do not measure; the real robots start at rest. So the world
        settles before the clock and the odometry start, and each odometry starts where its robot then stands."""
        for _ in range(int(round(self.settle_s / self.m.opt.timestep))):
            self.mj.mj_step(self.m, self.d)
        for r in self.robots:
            pos, (w, x, y, z) = self._base_pose(r)
            self.spawn[r] = (float(pos[0]), float(pos[1]), math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))

    def _world_to_odom(self):
        from mascot_base.robot import quaternion_from_rpy
        return [('world', R.frame(r, 'odom'), (x, y, 0.0), quaternion_from_rpy(0, 0, h))
                for r, (x, y, h) in self.spawn.items()]

    def _reset_schedule(self):
        self.next = dict(ctrl=self.t, lidar=self.t, cam=self.t, imu=self.t, marker=self.t, gt=self.t)

    def _on_reset(self, req, resp):
        self.mj.mj_resetData(self.m, self.d)
        for r in self.robots:
            M = R.CAD_NAME[r]
            for part, has in (('gate', R.HAS_GATE[r]), ('hook', R.HAS_HOOK[r])):
                if has:
                    self.drv.servo(f'{M}_{part}', 0)
                    self.drv.target[f'{M}_{part}'] = 0.0
            self.io[r].reset()
            self.enc[r] = (Encoder(), Encoder())
        self.inbox.clear()
        self.cam_queue.clear()
        self.scan_k, self.last_due, self.last_yaw, self.net_due = 0, 0.0, {}, {}
        self.mj.mj_forward(self.m, self.d)
        self._settle()                  # deterministic: the same settled poses as at start, so the odom frames still hold
        self.t = float(self.d.time)
        self._reset_schedule()
        self.wall0, self.sim0 = time.monotonic(), self.t
        self.get_logger().info('simulation reset')
        return resp

    # ------------------------------------------------------------------ loop
    def _tick(self):
        target = self.sim0 + (time.monotonic() - self.wall0) * self.rtf
        budget = time.monotonic() + 0.02
        steps = max(1, int(round(self.control_dt / self.m.opt.timestep)))
        while self.t + self.control_dt <= target + 1e-9 and time.monotonic() < budget:
            self._control()
            for _ in range(self.sub):       # the IMU (100 Hz) is sampled between the 50 Hz control steps, as on the robot
                self.drv.step(steps // self.sub)
                self.t = float(self.d.time)
                self._sensors()
            if self.rec is not None and self.t >= self.rec['next']:
                self._record()
                self.rec['next'] += self.rec['dt']
            if self.slog is not None and self.t >= self.slog['next']:
                self.slog['f'].write(np.concatenate(([self.t], self.d.qpos)).astype(np.float32).tobytes())
                self.slog['next'] += self.slog['dt']
        if target - self.t > 0.25:      # slower than the requested real-time factor: do not pile up
            self.wall0, self.sim0 = time.monotonic(), self.t
        if self.viewer is not None and self.viewer.is_running() and time.monotonic() >= self.view_next:
            self.viewer.sync()          # 30 Hz; also applies mouse pushes made in the viewer
            self.view_next = time.monotonic() + 1 / 30
        self.pub_clock.publish(Clock(clock=stamp(self.t)))

    def _control(self):
        d, st = self.d, stamp(self.t)
        while self.inbox and self.inbox[0][0] <= self.t + 1e-9:     # commands whose network delay is over
            _, _, callback, msg = heapq.heappop(self.inbox)
            callback(msg)
        for r in self.robots:
            i, M = self.ids[r], R.CAD_NAME[r]
            enc, sr = self.enc[r], i['stress']
            k = enc[0].rad_per_count                                  # whole encoder counts; forward = negative joint angle
            scale = [1.0 / (1.0 + e) for e in sr.get('wheel_radius_err', (0.0, 0.0))]   # a wheel off its nominal size
            play = self.play[r]                                       # the encoder is on the motor, the play after it
            (pl, vl), (pr, vr) = (e.update(math.floor((-d.qpos[j[0]] + b) * f / k), self.control_dt)
                                  for e, j, f, b in zip(enc, (i['wl'], i['wr']), scale, play))
            pos, vel = (pl, pr), (vl, vr)
            io = self.io[r]
            gate = io.gate_cmd if i['gate'] else None                # the robot reports the command: no servo feedback
            hook = self._hook_measured(i) if i['hook'] else None     # the servo's potentiometer
            left, right = io.update(st, self.control_dt, pos, vel, gate, hook)     # gyro: gyro_sample() in _imu
            if hook is not None:                                      # read by the follower docking to it
                js = JointState(name=['hook_joint'], position=[math.radians(hook)])
                js.header.stamp = st
                self._over_net(r, self.pub[r]['hook'].publish, js)
            if sr:                                                    # torque ripple
                left, right = (x * (1.0 + self.rng.normal(0.0, sr['ripple'])) for x in (left, right))
            for kk, x in enumerate((left, right)):                    # driving takes up the play on its side
                if abs(x) > 0.02 and sr.get('backlash'):
                    play[kk] = math.copysign(sr['backlash'][kk] / 2, x)
            if sr.get('sag_V'):                                       # the battery sags with the current drawn
                sag = 1.0 - sr['sag_V'] * (abs(left) + abs(right)) / 2 / sr.get('battery_V', 11.1)
                for a, g0 in zip((self.m.actuator(f'{M}_drive_R').id, self.m.actuator(f'{M}_drive_L').id), self.gain0[r]):
                    self.m.actuator_gainprm[a][0] = g0 * sag
            self.drv.drive(M, -right, -left)                          # Driver takes (CAD L, CAD R)
            if i['gate'] and io.gate_cmd is not None:
                self.drv.servo(f'{M}_gate', io.gate_cmd if R.role(r) == 'head' else -io.gate_cmd)
            if i['hook'] and io.hook_cmd is not None and not i['stuck_hook']:     # a stuck servo (fault) stays put
                self.drv.servo(f'{M}_hook', -io.hook_cmd)

    def _calibration(self, r):
        """What the robot's bring-up calibration told it (robot_stress: the truth plus the calibration's residual, the
        wheels' size as they roll: ROLLING); none when the world says calibrated: false (the calibration's own trials)."""
        sr = self.ids[r]['stress']
        if not self.world.get('calibrated', True):
            return {}
        return dict(gyro_scale=sr.get('gyro_scale_est', 0.0),     # stress off: calibrated perfectly
                    wheel_radius=tuple(R.WHEEL_RADIUS * ROLLING * (1.0 + e) for e in sr.get('wheel_radius_est', (0.0, 0.0))))

    def _over_net(self, r, send, msg):
        """A robot's reading on its way to another robot's node, over the same network as the commands (DelayedInbox:
        its outages, the readings' own order and draws, so the commands' stay as they were)."""
        n = self.net
        if not any(n.values()):
            return send(msg)
        if self.pot_rng.random() < n['drop']:
            return
        due = self.t + max(0.0, n['latency_s'] + self.pot_rng.normal(0.0, n['jitter_s']))
        due += n['spike_s'] if self.pot_rng.random() < n['spike'] else 0.0
        if self.outage_end - n['outage_s'] <= due < self.outage_end:
            due = self.outage_end
        self.net_due[r] = due = max(self.net_due.get(r, 0.0), due)
        heapq.heappush(self.inbox, (due, next(self.seq), send, msg))

    def _hook_measured(self, i):
        """The hook's angle (deg, open +) as its servo's potentiometer reads it, through the ADC and the two-point
        calibration (locked, open) made at bring-up: small residuals at both ends, the track's nonlinearity between."""
        true = -math.degrees(float(self.d.qpos[i['hook'][0]]))
        p = i['stress'].get('pot')
        if not p:
            return true
        x = min(max(true, 0.0), R.HOOK_OPEN_DEG) / R.HOOK_OPEN_DEG
        load = abs(float(self.d.actuator_force[i['hook_act']])) / self.S.SERVO['torque_Nm']      # 1: pushing at stall
        a = math.exp(-self.control_dt / 0.1)                     # the slow part: first order, 0.1 s
        i['pot_slow'] = a * i['pot_slow'] + math.sqrt(1 - a * a) * self.pot_rng.normal(0.0, p['drift'])
        m = (p['offset'] + true * (1.0 + p['gain']) + p['nonlin'] * math.sin(math.pi * x) + p['load'] * min(1.0, load)
             + i['pot_slow'] + self.pot_rng.normal(0.0, p['noise']))
        return round(m / 0.02) * 0.02                            # the ADC's step (ADS1115, the wiper divided to 3.3 V)

    def _due(self, key, dt):
        if self.t + 1e-9 >= self.next[key]:
            self.next[key] += dt * max(1, math.floor((self.t - self.next[key]) / dt) + 1)
            return True
        return False

    def _sensors(self):
        st = stamp(self.t)
        self._scan_slice()
        if self.renderer is not None and self._due('cam', self.cam_dt):
            for r in self.robots:          # render only the cameras someone is listening to
                if self.pub[r]['image'].get_subscription_count() or self.pub[r]['info'].get_subscription_count():
                    self._camera(r, st)
        while self.cam_queue and self.cam_queue[0][0] <= self.t + 1e-9:   # frames whose latency is over
            _, _, r, img, info = heapq.heappop(self.cam_queue)
            self.pub[r]['image'].publish(img)
            self.pub[r]['info'].publish(info)
        if self.imu_on and self._due('imu', self.imu_dt):
            for r in self.robots:
                if 'imu' not in self.dead.get(r, ()):              # a dead IMU: RobotIO steers by the wheels
                    self._imu(r, st)
        if self._due('gt', self.gt_dt):
            for r in self.robots:
                self._ground_truth(r, st)
        if self.pub_markers.get_subscription_count() and self._due('marker', self.marker_dt):
            self._markers(st)

    # ------------------------------------------------------------------ sensors
    def _scan_slice(self):
        """The C1 turns once per scan: each sensor step casts the next slice of rays (counter-clockwise), so a
        turning robot sees a skewed scan as on the real one. Published when the turn is complete, stamped at its start."""
        m, d, n, k = self.m, self.d, self.n_rays, self.scan_k
        lo, hi = k * n // self.n_sec, (k + 1) * n // self.n_sec
        if k == 0:
            self.scan_t0 = stamp(self.t)
        for r in self.robots:
            i, c = self.ids[r], hi - lo
            vec = (self.rays[r][lo:hi] @ d.site_xmat[i['lidar']].reshape(3, 3).T).ravel()
            dist, gid = np.empty(c), np.empty(c, np.int32)
            self.mj.mj_multiRay(m, d, d.site_xpos[i['lidar']].copy(), vec, self.geomgroup, 1, i['body'], gid, dist, None, c, R.LIDAR_RANGE[1])
            self.scan_buf[r][lo:hi] = self.S.lidar_ranges(dist, self.rng, self.lidar_noise, self.lidar_res, self.lidar_dropout, R.LIDAR_RANGE[0])
        self.scan_k = (k + 1) % self.n_sec
        if self.scan_k == 0:
            for r in self.robots:
                if 'lidar' in self.dead.get(r, ()):                # a dead lidar publishes nothing
                    continue
                msg = LaserScan()
                msg.header.stamp, msg.header.frame_id = self.scan_t0, R.frame(r, 'laser')
                msg.angle_min, msg.angle_max = -math.pi, math.pi - 2 * math.pi / n
                msg.angle_increment, msg.scan_time = 2 * math.pi / n, self.lidar_dt
                msg.time_increment = self.lidar_dt / n
                msg.range_min, msg.range_max = R.LIDAR_RANGE
                msg.ranges = self.scan_buf[r].astype(np.float32).tolist()
                self.pub[r]['scan'].publish(msg)

    def _camera(self, r, st):
        self.renderer.update_scene(self.d, camera=self.ids[r]['cam'])
        raw = self.renderer.render()
        if self.gpu_cam is not None:                             # the same, on the GPU; its noise set by a seed
            seed = int(self.rng.integers(2 ** 31 - 1)) if self.cam_model else 0
            img = self.gpu_cam(raw, self.cam_model, seed, self.lens_maps.get(r))
        else:
            if r in self.lens_maps:                              # the lens's distortion, before blur and noise
                import cv2
                raw = cv2.remap(raw, *self.lens_maps[r], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
            img = self.S.camera_model(raw, self.rng, self.cam_model)
        h, w = img.shape[:2]
        frame_id = R.frame(r, 'camera_optical_frame')
        msg = Image(height=h, width=w, encoding='rgb8', is_bigendian=0, step=3 * w, data=img.tobytes())
        msg.header.stamp, msg.header.frame_id = st, frame_id          # stamped at capture, published after the latency
        fy = (h / 2) / math.tan(math.radians(self.m.cam_fovy[self.m.camera(self.ids[r]['cam']).id]) / 2)
        cx, cy = w / 2 - 0.5, h / 2 - 0.5                 # OpenCV convention (pixel centres at integers), as a calibration gives
        est = self.ids[r]['stress'].get('lens_est', (0.0, 0.0))       # the intrinsic calibration's estimate
        info = CameraInfo(height=h, width=w, distortion_model='plumb_bob', d=[float(est[0]), float(est[1]), 0.0, 0.0, 0.0],
                          k=[fy, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
                          r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                          p=[fy, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0])
        info.header = msg.header
        heapq.heappush(self.cam_queue, (self.t + self.cam_latency, next(self.seq), r, msg, info))

    def _lens_maps(self, k, cam):
        """cv2.remap maps that turn the pinhole render into what a lens with radial distortion (k1, k2) delivers: each
        output pixel samples the render where its undistorted ray lands."""
        import cv2
        w, h = self.cam_w, self.cam_h
        f = (h / 2) / math.tan(math.radians(self.m.cam_fovy[self.m.camera(cam).id]) / 2)
        K = np.array([[f, 0, w / 2 - 0.5], [0, f, h / 2 - 0.5], [0, 0, 1]])
        uv = np.stack(np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32)), -1).reshape(-1, 1, 2)
        n = cv2.undistortPoints(uv, K, np.array([k[0], k[1], 0.0, 0.0, 0.0])).reshape(-1, 2)
        src = n * f + K[:2, 2]
        return src[:, 0].reshape(h, w).astype(np.float32), src[:, 1].reshape(h, w).astype(np.float32)

    def _imu(self, r, st):
        """GY-521 as the robot driver publishes it: rates and accelerations in base_link axes
        (the board's X arrow points forward), bias removed, no orientation; plus sensor noise. The chip's 44 Hz
        low-pass averages the rate, so z is the mean yaw rate since the last sample, not an instantaneous one."""
        d, i = self.d, self.ids[r]
        g, a = d.sensordata[i['gyro']:i['gyro'] + 3], d.sensordata[i['acc']:i['acc'] + 3]
        R_ = d.xmat[i['body']].reshape(3, 3)
        yaw = math.atan2(R_[1, 0], R_[0, 0])
        last = self.last_yaw.get(r)
        self.last_yaw[r] = yaw
        gz = g[2] if last is None else ((yaw - last + math.pi) % (2 * math.pi) - math.pi) / self.imu_dt
        sr = i['stress']
        gz *= 1.0 + sr.get('gyro_scale', 0.0)                   # the gyro's scale error
        if sr:                                              # what the start-up bias estimate leaves, and its slow drift;
            sr['gyro_bias'] = sr['gyro_bias'] + self.rng.normal(0.0, sr['gyro_walk'] * math.sqrt(self.imu_dt))
            gz += sr['gyro_bias'] + sr.get('gyro_warm', 0.0) * (1.0 - math.exp(-self.t / 120.0))   # and the warm-up
        gyro = np.array([-g[0], -g[1], gz]) + self.rng.normal(0.0, 0.003, 3)      # module axes -> base_link axes
        self.io[r].gyro_sample(gyro[2], self.imu_dt)
        acc = np.array([-a[0], -a[1], a[2]]) + self.rng.normal(0.0, 0.04, 3)
        self.pub[r]['imu'].publish(imu_msg(st, R.frame(r, 'imu_link'), gyro, acc))

    def _record(self):
        """One video frame, to ffmpeg: the robots' middle, followed smoothly; or (top) the arena from above, each module
        lettered, green moving, red standing still (under 1 cm/s and 0.02 rad/s between frames, as trials.py counts),
        the time and each module's still time in a panel beside it (nothing written over the arena but the letters)."""
        import cv2
        rc = self.rec
        if not rc['top']:
            c = np.mean([self._base_pose(r)[0] for r in self.robots], axis=0) if self.robots else np.zeros(3)
            rc['look'] = c if rc['look'] is None else 0.92 * rc['look'] + 0.08 * c
            rc['cam'].lookat[:] = (rc['look'][0], rc['look'][1], 0.05)
        rc['r'].update_scene(self.d, camera=rc['cam'])
        bgr = cv2.cvtColor(rc['r'].render(), cv2.COLOR_RGB2BGR)

        def text(img, s, at, col=(255, 255, 255), size=0.9, edge=5):
            cv2.putText(img, s, at, cv2.FONT_HERSHEY_SIMPLEX, size, (0, 0, 0), edge, cv2.LINE_AA)
            cv2.putText(img, s, at, cv2.FONT_HERSHEY_SIMPLEX, size, col, 2 if edge > 3 else 1, cv2.LINE_AA)
        if not rc['top']:
            text(bgr, f't = {self.t:5.1f} s', (16, 34))
        else:
            h, w = bgr.shape[:2]
            px = (h / 2) / (rc['cam'].distance * math.tan(math.radians(self.m.vis.global_.fovy) / 2))   # px per m (floor)
            side = np.full((h, rc['panel'], 3), 40, np.uint8)
            text(side, f't = {self.t:6.1f} s', (16, 42))
            text(side, 'green: moving', (16, h - 48), (70, 210, 70), 0.6, 3)
            text(side, 'red: standing still', (16, h - 20), (70, 70, 235), 0.6, 3)
            for i, r in enumerate(self.robots):
                pos, (qw, qx, qy, qz) = self._base_pose(r)            # (not w: the frame's width)
                yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
                q, rc['last'][r] = rc['last'].get(r), (pos[0], pos[1], yaw)
                still = q is not None and math.hypot(pos[0] - q[0], pos[1] - q[1]) < 0.01 * rc['dt'] \
                    and abs((yaw - q[2] + math.pi) % (2 * math.pi) - math.pi) < 0.02 * rc['dt']
                rc['still'][r] += rc['dt'] * still
                rc['since'][r] = rc['since'][r] + rc['dt'] if still else 0.0
                col, n = ((70, 70, 235) if still else (70, 210, 70)), r[0].upper()
                text(bgr, n, (int(w / 2 + pos[0] * px) + 8, int(h / 2 - pos[1] * px) - 8), col, 0.55, 3)
                text(side, f'{n}  ' + (f'still {rc["since"][r]:.0f} s' if still else 'moving'), (16, 110 + 80 * i), col, 0.8)
                text(side, f'total still {rc["still"][r]:.0f} s', (48, 142 + 80 * i), (225, 225, 225), 0.6, 3)
            bgr = np.hstack([bgr, side])
        try:
            rc['ff'].stdin.write(bgr.tobytes())
        except (BrokenPipeError, ValueError):
            self.rec = None

    def _base_pose(self, r):
        d, b = self.d, self.ids[r]['body']
        R_ = d.xmat[b].reshape(3, 3)
        pos = d.xpos[b] + R_ @ np.array([R.AXLE_X_CAD, 0.0, 0.0])
        return pos, qmul(tuple(d.xquat[b]), Q_TURN)

    def _ground_truth(self, r, st):
        d, b = self.d, self.ids[r]['body']
        pos, (w, x, y, z) = self._base_pose(r)
        msg = Odometry()
        msg.header.stamp, msg.header.frame_id, msg.child_frame_id = st, 'world', R.frame(r, 'base_link')
        pp = msg.pose.pose
        pp.position.x, pp.position.y, pp.position.z = map(float, pos)
        pp.orientation.w, pp.orientation.x, pp.orientation.y, pp.orientation.z = w, x, y, z
        v = np.zeros(6)
        self.mj.mj_objectVelocity(self.m, d, self.mj.mjtObj.mjOBJ_BODY, b, v, 0)     # world frame (rot, lin) at the body CoM
        lin = v[3:] + np.cross(v[:3], pos - d.xipos[b])                                 # moved to base_link
        Rm = d.xmat[b].reshape(3, 3)
        lin, rot = Rm.T @ lin, Rm.T @ v[:3]                                              # module axes; base_link x, y = -x, -y
        msg.twist.twist.linear.x, msg.twist.twist.linear.y = float(-lin[0]), float(-lin[1])
        msg.twist.twist.angular.z = float(rot[2])
        self.pub[r]['gt'].publish(msg)
        i, js = self.ids[r], JointState()
        js.header.stamp = st
        for name, j, sign in (('gate_joint', i['gate'], 1.0 if R.role(r) == 'head' else -1.0), ('hook_joint', i['hook'], -1.0),
                              ('wheel_left_joint', i['wl'], -1.0), ('wheel_right_joint', i['wr'], -1.0)):   # forward +
            if j:
                js.name.append(name)
                js.position.append(sign * float(d.qpos[j[0]]))
        if js.name:
            self.pub[r]['gt_js'].publish(js)

    def _markers(self, st):
        m, d = self.m, self.d
        assets = Path(self.S.A)
        arr = MarkerArray()
        k = 0
        for r in self.robots:
            M = R.CAD_NAME[r]
            for body in ['chassis', 'wheel_L', 'wheel_R'] + (['gate'] if R.HAS_GATE[r] else []) + (['hook'] if R.HAS_HOOK[r] else []):
                bid = m.body(M if body == 'chassis' else f'{M}_{body}').id
                mk = Marker(ns=r, id=k, type=Marker.MESH_RESOURCE, action=Marker.ADD)
                mk.header.stamp, mk.header.frame_id = st, 'world'
                mk.mesh_resource = 'file://' + str(assets / f'{M}_{body}_visual.stl')
                mk.scale.x = mk.scale.y = mk.scale.z = 1.0
                mk.color.r, mk.color.g, mk.color.b, mk.color.a = {'gate': (.85, .55, .2), 'hook': (.3, .6, .35)}.get(body, (.62, .70, .78) if body == 'chassis' else (.15, .15, .15)) + (1.0,)
                self._pose(mk.pose, d.xpos[bid], d.xquat[bid])
                arr.markers.append(mk)
                k += 1
        for j in range(self.n_boxes):
            bid = m.body(f'box{j}').id
            g = m.body_geomadr[bid]
            mk = Marker(ns='boxes', id=j, type=Marker.CUBE, action=Marker.ADD)
            mk.header.stamp, mk.header.frame_id = st, 'world'
            mk.scale.x, mk.scale.y, mk.scale.z = (2 * float(s) for s in m.geom_size[g])
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = map(float, m.geom_rgba[g])
            self._pose(mk.pose, d.geom_xpos[g], None, d.geom_xmat[g])
            arr.markers.append(mk)
        self.pub_markers.publish(arr)

    def _pose(self, pose, pos, quat, mat=None):
        if quat is None:
            quat = np.empty(4)
            self.mj.mju_mat2Quat(quat, mat)
        pose.position.x, pose.position.y, pose.position.z = map(float, pos)
        pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = map(float, quat)


def main():
    rclpy.init()
    node = SimBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():                  # stopped (SIGINT), the context goes away under a timer still publishing
            raise
    finally:
        if node.rec is not None:        # ffmpeg finishes the video at the end of its input (its own session: a trial's
            node.rec['ff'].stdin.close()  # processes are stopped as a group, and a killed ffmpeg leaves no index)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
