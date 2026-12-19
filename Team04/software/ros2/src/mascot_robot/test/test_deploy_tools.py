import json
import math
import os
import subprocess
import threading
import time
import urllib.error
import urllib.request

import cv2
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Empty

from mascot_robot.focus import pack_vcm_value, sharpness_score
from mascot_robot.operator_web import (
    DEADMAN_TIMEOUT_S,
    HARD_MAX_V,
    TRAIN_MAX_V,
    OperatorWebNode,
    clamp_manual_cmd,
    ramp_toward,
)
from mascot_robot.scan_adapter import ScanAdapter
from mascot_robot.sensor_test import annotate_vision, measure_center_hsv, quadrant_clearances


def test_pack_vcm_value_and_sharpness():
    assert pack_vcm_value(0) == b'\x00\x00'
    assert pack_vcm_value(1023) == bytes([(1023 >> 4) & 0x3F, (1023 << 4) & 0xF0])
    assert pack_vcm_value(-50) == pack_vcm_value(0)
    assert pack_vcm_value(9999) == pack_vcm_value(1023)

    sharp = np.zeros((200, 200, 3), dtype=np.uint8)
    sharp[60:140, 60:140] = 255
    blur = cv2.GaussianBlur(sharp, (21, 21), 5.0)
    assert sharpness_score(sharp) > sharpness_score(blur) * 5.0


def test_quadrant_clearances_and_hsv():
    sc = LaserScan()
    n = 500
    sc.angle_min = -math.pi
    sc.angle_increment = 2 * math.pi / n
    ranges = np.full(n, 4.0, dtype=np.float32)
    # Place obstacle 0.60 m straight ahead (angle 0 -> index n//2)
    ranges[n // 2] = 0.60
    # Place obstacle 1.20 m to the left (+90 deg -> index 3*n//4)
    ranges[3 * n // 4] = 1.20
    sc.ranges = ranges.tolist()
    q = quadrant_clearances(sc)
    assert abs(q['front_m'] - 0.60) < 0.01
    assert abs(q['left_m'] - 1.20) < 0.01
    assert q['nearest']['range_m'] == 0.60
    assert abs(q['nearest']['bearing_deg']) < 1.0

    # Synthetic red patch in center should measure hue near 0/360 and high S/V
    rgb = np.full((240, 320, 3), (200, 30, 30), dtype=np.uint8)
    hsv = measure_center_hsv(rgb)
    dh = abs((hsv['hue_deg_mean'] - 0.0 + 180.0) % 360.0 - 180.0)
    assert dh < 10.0 and hsv['s_median'] > 180 and hsv['v_median'] > 150
    ann = annotate_vision(rgb, [], {}, hsv_box=hsv['patch_box'])
    assert ann.shape == rgb.shape


def test_clamp_and_ramp():
    v, w = clamp_manual_cmd(1.0, 3.0, 0.20, 0.80, is_train=False)
    assert math.isclose(v, 0.20) and math.isclose(w, 0.80)
    v, w = clamp_manual_cmd(1.0, 3.0, 0.50, 2.00, is_train=False)
    assert math.isclose(v, HARD_MAX_V)
    v, w = clamp_manual_cmd(1.0, 3.0, 0.30, 0.80, is_train=True)
    assert math.isclose(v, TRAIN_MAX_V)
    assert math.isclose(ramp_toward(0.0, 0.20, 0.05), 0.05)
    assert math.isclose(ramp_toward(0.18, 0.20, 0.05), 0.20)


def test_scan_adapter_publishes_reliable_qos():
    rclpy.init()
    node = ScanAdapter()
    try:
        assert node.pub.qos_profile.reliability == ReliabilityPolicy.RELIABLE
    finally:
        node.destroy_node()
        rclpy.shutdown()


def _http_json(url, payload=None):
    data = None if payload is None else json.dumps(payload).encode('utf-8')
    req = urllib.request.Request(url, data=data, headers={'Content-Type': 'application/json'} if data else {})
    try:
        with urllib.request.urlopen(req, timeout=3.0) as resp:
            return resp.status, json.loads(resp.read().decode('utf-8'))
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read().decode('utf-8'))


def test_operator_web_http_safety_and_deadman():
    rclpy.init(args=['--ros-args', '-p', 'port:=0', '-p', 'default_robot:=head', '-p', 'robots:=[head]'])
    node = OperatorWebNode()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    stops = []
    node.create_subscription(Empty, '/train/stop', lambda _: stops.append(1), 10)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    base = f'http://127.0.0.1:{node.port}'
    try:
        # 1. Index page & state snapshot
        with urllib.request.urlopen(base + '/', timeout=3.0) as r:
            assert r.status == 200
            assert b'MASCOT Live Console' in r.read()
        code, st = _http_json(base + '/api/state')
        assert code == 200 and st['mode'] == 'monitor' and st['estop'] is False

        # 2. Placeholder JPEG works before any camera frame arrives
        with urllib.request.urlopen(base + '/api/snapshot/head.jpg', timeout=3.0) as r:
            jpg = r.read()
            assert r.status == 200 and jpg[:3] == b'\xff\xd8\xff'

        # 3. Manual drive rejected while in MONITOR mode
        code, res = _http_json(base + '/api/drive', {'v': 0.1, 'w': 0.0})
        assert code == 409 and res['ok'] is False

        # 4. Switch to MANUAL, send clamped drive command, verify dead-man auto-stop
        code, res = _http_json(base + '/api/mode', {'mode': 'manual', 'v_cap': 0.12, 'w_cap': 0.50})
        assert code == 200 and res['ok'] is True
        code, res = _http_json(base + '/api/drive', {'v': 0.90, 'w': -2.0})
        assert code == 200 and res['detail']['v'] == 0.12 and res['detail']['w'] == -0.50
        time.sleep(0.15)
        _, st = _http_json(base + '/api/state')
        assert st['cmd']['v'] > 0.0
        # Stop sending heartbeats -> dead-man must ramp velocity back to 0
        time.sleep(DEADMAN_TIMEOUT_S + 0.35)
        _, st = _http_json(base + '/api/state')
        assert st['cmd']['v'] == 0.0 and st['cmd']['w'] == 0.0

        # 5. E-STOP locks manual & servos and publishes /train/stop
        code, res = _http_json(base + '/api/estop', {})
        assert code == 200 and res['estop'] is True
        time.sleep(0.1)
        assert len(stops) >= 1
        code, _ = _http_json(base + '/api/mode', {'mode': 'manual'})
        assert code == 409
        code, _ = _http_json(base + '/api/servo', {'robot': 'head', 'kind': 'gate', 'deg': 90})
        assert code == 409
        code, _ = _http_json(base + '/api/resume', {})
        assert code == 200
        code, _ = _http_json(base + '/api/servo', {'robot': 'head', 'kind': 'gate', 'deg': 90})
        assert code == 200
    finally:
        node.shutdown()
        ex.shutdown()
        node.destroy_node()
        rclpy.shutdown()


def test_prepare_sd_dry_run(tmp_path):
    wifi = tmp_path / 'wifi.env'
    wifi.write_text('WIFI1_PSK=testpass1\nWIFI2_PSK=testpass2\n')
    boot = tmp_path / 'system-boot'
    script = os.path.abspath(os.path.join(os.path.dirname(__file__), '../../..', 'pi', 'prepare_sd.sh'))
    env = dict(os.environ, WIFI_ENV=str(wifi))
    r = subprocess.run([script, 'chest', str(boot), '--dry-run'], env=env, capture_output=True, text=True, check=True)
    assert 'mascot-chest' in r.stdout
    net = (boot / 'network-config').read_text()
    ud = (boot / 'user-data').read_text()
    cfg = (boot / 'config.txt').read_text()
    assert '172.20.10.12/28' in net and 'testpass1' in net
    assert 'hostname: mascot-chest' in ud and 'avahi-daemon' in ud
    assert 'dtoverlay=ov5647' in cfg and 'dtparam=i2c_vc=on' in cfg and 'dtoverlay=pwm-2chan' in cfg
