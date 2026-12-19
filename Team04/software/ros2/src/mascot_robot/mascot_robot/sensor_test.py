"""Staged bring-up diagnostic & sim2real verification for RPLIDAR C1 + Arducam B0176.

Works with ONLY LiDAR and Camera connected (launch mascot_robot sensors_bench.launch.py first),
or against a full robot or MuJoCo simulation.

Stages:
  hw      Verify scan_raw (sllidar layout), scan (scan_adapter RELIABLE 500 bins from -pi),
          camera_info (intrinsics), image_raw (rate, encoding, sharpness, latency), and Pi CPU timing.
  lidar   Verify 4-quadrant distances (for laser_yaw_deg alignment) and live LiDAR box candidates.
  vision  Run mascot_perception boxes & AprilTag detectors on live frames, check /<robot>/objects,
          and optionally save annotated overlay JPEG + raw frame.
  hsv     Measure real-world HSV values of the central patch (hold a colored box in front of the lens)
          and compare against mascot_perception.boxes.CLASSES thresholds.
  all     Run hw + lidar + vision + hsv in sequence and save a JSON report.

Examples:
    ros2 run mascot_robot sensor_test --robot head --stage all --save-dir /tmp/mascot_check
    ros2 run mascot_robot sensor_test --robot head --stage lidar --duration 5
    ros2 run mascot_robot sensor_test --robot head --stage hsv
"""
import argparse
import json
import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from mascot_base.robot import CAMERA_HFOV_DEG, LIDAR_SAMPLES, REST_PITCH_DEG, TAG_IDS
from mascot_base.ros_io import rgb_of
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan


def quadrant_clearances(scan):
    """Return min finite range (m) in front (0), left (+90), right (-90), rear (+-180) +-10 deg wedges,
    plus the overall nearest return (range_m, bearing_deg)."""
    r = np.asarray(scan.ranges, float)
    a = scan.angle_min + scan.angle_increment * np.arange(len(r))
    a = (a + math.pi) % (2 * math.pi) - math.pi
    ok = np.isfinite(r) & (r > 0.04) & (r < 12.0)

    def wedge(center_deg, half_deg=10.0):
        d = np.abs((a - math.radians(center_deg) + math.pi) % (2 * math.pi) - math.pi)
        m = ok & (d <= math.radians(half_deg))
        return round(float(r[m].min()), 3) if m.any() else None

    nearest = None
    if ok.any():
        idx = int(np.argmin(np.where(ok, r, np.inf)))
        nearest = dict(range_m=round(float(r[idx]), 3), bearing_deg=round(math.degrees(float(a[idx])), 1))
    return dict(
        front_m=wedge(0.0),
        left_m=wedge(90.0),
        right_m=wedge(-90.0),
        rear_m=wedge(180.0),
        nearest=nearest,
        valid_pct=round(100.0 * float(ok.mean()), 1) if len(r) else 0.0,
    )


def nominal_K(width, height):
    fx = (width / 2.0) / math.tan(math.radians(CAMERA_HFOV_DEG / 2.0))
    return np.array([[fx, 0.0, (width - 1) / 2.0], [0.0, fx, (height - 1) / 2.0], [0.0, 0.0, 1.0]])


def measure_center_hsv(rgb, frac=0.12):
    """Measure OpenCV HSV statistics (hue in deg 0..360, S 0..255, V 0..255) in the central patch."""
    h, w = rgb.shape[:2]
    dh, dw = max(4, int(h * frac / 2)), max(4, int(w * frac / 2))
    cy, cx = h // 2, w // 2
    patch = rgb[cy - dh:cy + dh, cx - dw:cx + dw]
    hsv = cv2.cvtColor(patch, cv2.COLOR_RGB2HSV_FULL)
    hue_deg = hsv[:, :, 0].astype(float) * (360.0 / 256.0)
    sat = hsv[:, :, 1].astype(float)
    val = hsv[:, :, 2].astype(float)
    # Circular median/mean for hue
    rad = np.radians(hue_deg)
    hue_mean = math.degrees(math.atan2(float(np.mean(np.sin(rad))), float(np.mean(np.cos(rad))))) % 360.0
    return dict(
        hue_deg_mean=round(hue_mean, 1),
        s_median=round(float(np.median(sat)), 1),
        s_p10=round(float(np.percentile(sat, 10)), 1),
        v_median=round(float(np.median(val)), 1),
        v_p10=round(float(np.percentile(val, 10)), 1),
        patch_box=[cx - dw, cy - dh, cx + dw, cy + dh],
    )


def annotate_vision(rgb, dets, tags, hsv_box=None, bbox_scale=1.0):
    """Draw box detections, AprilTags, and optional HSV crosshair on an RGB image (returns BGR for cv2.imwrite).
    bbox_scale: scale factor passed to boxes.detect_scaled (its bbox is in shrunk pixels, so we divide by bbox_scale)."""
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    inv = 1.0 / max(float(bbox_scale), 1e-6)
    h_img = bgr.shape[0]
    colors = {'tier1': (40, 40, 230), 'tier2': (0, 210, 240), 'tier3': (240, 110, 40), 'tower': (40, 210, 60)}
    for d in dets:
        x0, y0, x1, y1 = [int(round(v * inv)) for v in d['bbox']]
        col = colors.get(d['cls'], (220, 220, 220))
        cv2.rectangle(bgr, (x0, y0), (x1, y1), col, 3)
        st = 'stand' if d['standing'] else 'lie'
        unc = '?' if d.get('uncertain') else ''
        xy = d['xy']
        lbl = f"{d['cls']}{unc} {st} ({xy[0]:.2f},{xy[1]:.2f}m)"
        ty = y0 - 8 if y0 >= 28 else min(h_img - 8, y1 + 22)
        cv2.putText(bgr, lbl, (max(4, x0), ty), cv2.FONT_HERSHEY_SIMPLEX, 0.65, col, 2, cv2.LINE_AA)
    for tid, corners in tags.items():
        pts = np.round(corners).astype(int).reshape(-1, 1, 2)
        cv2.polylines(bgr, [pts], True, (255, 0, 255), 3)
        c = corners.mean(axis=0).astype(int)
        cv2.putText(bgr, f'Tag {tid}', (int(c[0]) - 25, max(24, int(c[1]) - 12)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.75, (255, 0, 255), 2, cv2.LINE_AA)
    if hsv_box is not None:
        x0, y0, x1, y1 = hsv_box
        cv2.rectangle(bgr, (x0, y0), (x1, y1), (255, 255, 255), 2)
    return bgr


class SensorProbe(Node):
    def __init__(self, robot):
        super().__init__('sensor_test')
        self.robot = robot
        ns = f'/{robot}'
        self.times = {k: [] for k in ('scan_raw', 'scan', 'camera_info', 'image_raw', 'objects')}
        self.last = {}
        self.ages_ms = []
        self.create_subscription(LaserScan, f'{ns}/scan_raw', lambda m: self._got('scan_raw', m), qos_profile_sensor_data)
        # Subscribe /scan with RELIABLE QoS (depth 5) — exact same QoS as objects/mission/skills!
        self.create_subscription(LaserScan, f'{ns}/scan', lambda m: self._got('scan', m), 5)
        self.create_subscription(CameraInfo, f'{ns}/camera/camera_info', lambda m: self._got('camera_info', m), 2)
        self.create_subscription(Image, f'{ns}/camera/image_raw', self._on_image, 2)
        try:
            from mascot_interfaces.msg import Objects
            self.create_subscription(Objects, f'{ns}/objects', lambda m: self._got('objects', m), 5)
        except ImportError:
            pass

    def _got(self, key, msg):
        self.times[key].append(time.monotonic())
        self.last[key] = msg

    def _on_image(self, msg):
        self._got('image_raw', msg)
        stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if stamp_s > 0 and now_s > 0 and abs(now_s - stamp_s) < 3600.0:
            self.ages_ms.append((now_s - stamp_s) * 1e3)

    def rate(self, key):
        ts = self.times[key]
        if len(ts) < 2:
            return 0.0
        return (len(ts) - 1) / max(ts[-1] - ts[0], 1e-6)


def _fmt(status, label, detail):
    tag = {'PASS': '[PASS]', 'WARN': '[WARN]', 'FAIL': '[FAIL]', 'INFO': '[INFO]'}[status]
    print(f'  {tag} {label:22s} {detail}')
    return dict(status=status, label=label, detail=detail)


def run_test(robot, stage='all', duration=4.0, detect_scale=0.5, lean_deg=0.0, mount_rpy=(0.0, 0.0, 0.0), save_dir='', min_scan_hz=7.0):
    rclpy.init()
    node = SensorProbe(robot)
    report = dict(robot=robot, stage=stage, checks=[], lidar={}, vision={}, hsv={}, timing_ms={})
    try:
        print(f'=== MASCOT Sensor Test: /{robot} (stage={stage}, listening {duration:.1f}s) ===')
        t_end = time.monotonic() + duration
        while time.monotonic() < t_end and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)

        def rec(status, label, detail):
            report['checks'].append(_fmt(status, label, detail))

        # --- Stage: HW ---
        if stage in ('all', 'hw'):
            print('\n[1/4] Hardware Topics & Timing')
            raw = node.last.get('scan_raw')
            if raw is not None:
                rec('PASS' if node.rate('scan_raw') > 5 else 'WARN', 'scan_raw (sllidar)',
                    f'{node.rate("scan_raw"):.1f} Hz, {len(raw.ranges)} rays, '
                    f'angle=[{math.degrees(raw.angle_min):.1f}, {math.degrees(raw.angle_max):.1f}] deg, '
                    f'inc={math.degrees(raw.angle_increment):.3f} deg')
            else:
                rec('INFO', 'scan_raw (sllidar)', 'not seen (normal in MuJoCo sim; on Pi check sllidar_node & /dev/ttyUSB0)')

            sc = node.last.get('scan')
            if sc is not None:
                hz = node.rate('scan')
                ok_layout = len(sc.ranges) == LIDAR_SAMPLES and abs(sc.angle_min + math.pi) < 1e-3
                rec('PASS' if hz >= min_scan_hz and ok_layout else 'FAIL', 'scan (RELIABLE)',
                    f'{hz:.1f} Hz, {len(sc.ranges)} bins from {math.degrees(sc.angle_min):.1f} deg')
            else:
                rec('FAIL', 'scan (RELIABLE)', 'NO scan received on RELIABLE QoS (check scan_adapter / sllidar_node)')

            info = node.last.get('camera_info')
            if info is not None:
                fx = float(info.k[0])
                st = 'PASS' if node.rate('camera_info') > 5 and fx > 0 else 'WARN'
                rec(st, 'camera_info',
                    f'{node.rate("camera_info"):.1f} Hz, {info.width}x{info.height}, fx={fx:.1f}'
                    + (' (UNCALIBRATED K=0!)' if fx <= 0 else ''))
            else:
                rec('FAIL', 'camera_info', 'NO camera_info received')

            img_msg = node.last.get('image_raw')
            if img_msg is not None:
                rgb = rgb_of(img_msg)
                gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
                sharp = float(cv2.Laplacian(gray, cv2.CV_64F).var())
                age = float(np.median(node.ages_ms)) if node.ages_ms else 0.0
                rec('PASS' if node.rate('image_raw') > 5 else 'WARN', 'camera/image_raw',
                    f'{node.rate("image_raw"):.1f} Hz, {img_msg.width}x{img_msg.height} {img_msg.encoding}, '
                    f'brightness={float(gray.mean()):.1f}, sharpness={sharp:.1f}, age={age:.0f}ms')
                # Benchmark real-frame perception speed on this machine
                try:
                    from mascot_perception.boxes import detect_scaled
                    from mascot_perception.camera import FloorCamera
                    from mascot_perception.tags import find as find_tags
                    K = np.array(info.k, float).reshape(3, 3) if (info is not None and info.k[0] > 0) else nominal_K(img_msg.width, img_msg.height)
                    D = np.array(info.d, float) if (info is not None and info.k[0] > 0) else np.zeros(5)
                    cam = FloorCamera(K, D, mount_rpy_deg=mount_rpy, lean_deg=lean_deg)
                    t0 = time.perf_counter(); detect_scaled(rgb, cam, 0.5); t_box_half = (time.perf_counter() - t0) * 1e3
                    t0 = time.perf_counter(); find_tags(gray); t_tag_full = (time.perf_counter() - t0) * 1e3
                    h, w = gray.shape
                    win = np.ascontiguousarray(gray[max(0, h // 2 - 150):h // 2 + 150, max(0, w // 2 - 150):w // 2 + 150])
                    t0 = time.perf_counter(); find_tags(win); t_tag_roi = (time.perf_counter() - t0) * 1e3
                    report['timing_ms'] = dict(boxes_half=round(t_box_half, 1), tag_full=round(t_tag_full, 1), tag_roi300=round(t_tag_roi, 1))
                    rec('PASS' if t_box_half < 300 else 'WARN', 'CPU perception',
                        f'boxes(0.5x)={t_box_half:.1f}ms, tag(full)={t_tag_full:.1f}ms, tag(300px)={t_tag_roi:.1f}ms')
                except Exception as e:
                    rec('WARN', 'CPU perception', f'skipped ({e})')
            else:
                rec('FAIL', 'camera/image_raw', 'NO image_raw received (check camera_ros & dtoverlay=ov5647)')

        # --- Stage: LiDAR ---
        if stage in ('all', 'lidar'):
            print('\n[2/4] LiDAR Orientation & Box Candidates')
            sc = node.last.get('scan')
            if sc is None:
                rec('FAIL', 'lidar_check', 'no /scan available')
            else:
                q = quadrant_clearances(sc)
                report['lidar']['quadrants'] = q
                rec('PASS' if q['valid_pct'] > 20 else 'WARN', 'quadrants (m)',
                    f"front={q['front_m']}  left={q['left_m']}  right={q['right_m']}  rear={q['rear_m']}  "
                    f"valid={q['valid_pct']}%  nearest={q['nearest']}")
                try:
                    from mascot_perception.scan import candidates
                    cands = candidates(np.asarray(sc.ranges, float), sc.angle_min, sc.angle_increment, max_range=3.5)
                    report['lidar']['candidates'] = [
                        dict(x=round(float(c['xy'][0]), 3), y=round(float(c['xy'][1]), 3),
                             range_m=round(math.hypot(*c['xy']), 3),
                             bearing_deg=round(math.degrees(math.atan2(c['xy'][1], c['xy'][0])), 1),
                             width_mm=round(float(c['width']) * 1e3, 1), rays=int(len(c['idx'])))
                        for c in cands
                    ]
                    rec('INFO', 'lidar candidates', f'{len(cands)} box/post-sized runs within 3.5 m')
                    for c in report['lidar']['candidates'][:8]:
                        print(f"       -> ({c['x']:+.2f}, {c['y']:+.2f}) m | r={c['range_m']:.2f}m "
                              f"bearing={c['bearing_deg']:+.1f}deg | width={c['width_mm']:.0f}mm ({c['rays']} rays)")
                except Exception as e:
                    rec('WARN', 'lidar candidates', f'skipped ({e})')

        # --- Stage: Vision ---
        if stage in ('all', 'vision'):
            print('\n[3/4] Camera Box/Tower & AprilTag Detection')
            img_msg = node.last.get('image_raw')
            info = node.last.get('camera_info')
            if img_msg is None:
                rec('FAIL', 'vision_check', 'no image_raw available')
            else:
                rgb = rgb_of(img_msg)
                gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
                K = np.array(info.k, float).reshape(3, 3) if (info is not None and info.k[0] > 0) else nominal_K(img_msg.width, img_msg.height)
                D = np.array(info.d, float) if (info is not None and info.k[0] > 0) else np.zeros(5)
                try:
                    from mascot_perception.boxes import detect_scaled
                    from mascot_perception.camera import FloorCamera
                    from mascot_perception.tags import find as find_tags, leader_pose
                    cam = FloorCamera(K, D, mount_rpy_deg=mount_rpy, lean_deg=lean_deg)
                    dets = detect_scaled(rgb, cam, detect_scale)
                    tags = find_tags(gray, want=TAG_IDS.get(robot))
                    report['vision']['boxes'] = [
                        dict(cls=d['cls'], standing=bool(d['standing']), uncertain=bool(d['uncertain']),
                             xy=[round(float(d['xy'][0]), 3), round(float(d['xy'][1]), 3)],
                             length_m=None if d.get('length_m') is None else round(float(d['length_m']), 3),
                             height_m=None if d.get('height_m') is None else round(float(d['height_m']), 3))
                        for d in dets
                    ]
                    rec('INFO', 'boxes detected', f'{len(dets)} colored objects (scale={detect_scale})')
                    for b in report['vision']['boxes']:
                        print(f"       -> {b['cls']:5s} {'stand' if b['standing'] else 'lie  '} "
                              f"{'uncertain' if b['uncertain'] else 'CONFIRMED'} xy={b['xy']} "
                              f"len={b['length_m']} h={b['height_m']}")
                    tag_list = []
                    for tid, corners in tags.items():
                        lp = leader_pose(corners, cam)
                        side_px = float(np.linalg.norm(corners[1] - corners[0]))
                        entry = dict(id=int(tid), side_px=round(side_px, 1),
                                     leader_pose=None if lp is None else [round(lp[0], 3), round(lp[1], 3), round(math.degrees(lp[2]), 1)])
                        tag_list.append(entry)
                    report['vision']['tags'] = tag_list
                    rec('INFO', 'apriltags 36h11', f'{len(tag_list)} tags found')
                    for t in tag_list:
                        print(f"       -> Tag ID {t['id']} ({t['side_px']} px) leader_pose(x,y,yaw_deg)={t['leader_pose']}")

                    objs = node.last.get('objects')
                    if objs is not None:
                        rec('PASS', '/objects node', f'{node.rate("objects"):.1f} Hz, {len(objs.objects)} tracked objects')
                    else:
                        rec('INFO', '/objects node', 'not seen (optional if running robot.launch.py without objects node)')

                    if save_dir:
                        os.makedirs(save_dir, exist_ok=True)
                        hsv_box = measure_center_hsv(rgb)['patch_box'] if stage in ('all', 'hsv') else None
                        ann = annotate_vision(rgb, dets, tags, hsv_box=hsv_box, bbox_scale=detect_scale)
                        cv2.imwrite(os.path.join(save_dir, f'{robot}_vision_annotated.jpg'), ann, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
                        cv2.imwrite(os.path.join(save_dir, f'{robot}_raw.png'), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
                        rec('INFO', 'saved images', f'{save_dir}/{robot}_vision_annotated.jpg & {robot}_raw.png')
                except Exception as e:
                    rec('FAIL', 'vision_check', f'exception: {e}')

        # --- Stage: HSV ---
        if stage in ('all', 'hsv'):
            print('\n[4/4] Center-Patch HSV Color Check (Real-World Lighting vs Sim Thresholds)')
            img_msg = node.last.get('image_raw')
            if img_msg is None:
                rec('FAIL', 'hsv_check', 'no image_raw available')
            else:
                rgb = rgb_of(img_msg)
                hsv = measure_center_hsv(rgb)
                report['hsv'] = hsv
                try:
                    from mascot_perception.boxes import CLASSES
                    matches = []
                    for cls, p in CLASSES.items():
                        dh = abs((hsv['hue_deg_mean'] - p['hue'] + 180.0) % 360.0 - 180.0)
                        if dh <= p['width'] and hsv['s_median'] >= p['s_min'] and hsv['v_median'] >= p['v_min']:
                            matches.append(cls)
                    rec('INFO', 'center patch HSV',
                        f"H={hsv['hue_deg_mean']} deg, S={hsv['s_median']} (p10 {hsv['s_p10']}), "
                        f"V={hsv['v_median']} (p10 {hsv['v_p10']}) -> matches={matches or 'none'}")
                except Exception:
                    rec('INFO', 'center patch HSV', str(hsv))

        if save_dir:
            os.makedirs(save_dir, exist_ok=True)
            out_json = os.path.join(save_dir, f'{robot}_sensor_report.json')
            with open(out_json, 'w') as f:
                json.dump(report, f, indent=2)
            print(f'\nSaved report: {out_json}')

        fails = [c for c in report['checks'] if c['status'] == 'FAIL']
        print('\nSUMMARY: ' + ('ALL CHECKS PASSED' if not fails else f'{len(fails)} FAILED'))
        return 0 if not fails else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv=None):
    ap = argparse.ArgumentParser(description='MASCOT LiDAR + Camera bring-up test suite')
    ap.add_argument('--robot', default='head', choices=('head', 'chest', 'abdomen'))
    ap.add_argument('--stage', default='all', choices=('all', 'hw', 'lidar', 'vision', 'hsv'))
    ap.add_argument('--duration', type=float, default=4.0, help='Seconds to collect live topics (default: 4.0)')
    ap.add_argument('--detect-scale', type=float, default=0.5)
    ap.add_argument('--lean-deg', type=float, default=0.0, help='Chassis lean deg (0.0 flat bench, 0.818 on skids)')
    ap.add_argument('--save-dir', default='', help='Optional directory to save annotated JPEG and JSON report')
    ap.add_argument('--min-scan-hz', type=float, default=7.0, help='Minimum /scan Hz to pass (default: 7.0 for 10 Hz C1)')
    args = ap.parse_args(argv)
    sys.exit(run_test(args.robot, args.stage, args.duration, args.detect_scale, args.lean_deg,
                      save_dir=args.save_dir, min_scan_hz=args.min_scan_hz))


if __name__ == '__main__':
    main()
