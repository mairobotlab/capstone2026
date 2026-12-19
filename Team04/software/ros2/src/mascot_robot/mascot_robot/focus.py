"""Arducam B0176 (OV5647 motorized focus) VCM focus controller & ROS autofocus helper.

The B0176 VCM driver chip (DW9714-compatible) listens at I2C address 0x0c on the camera I2C bus
(typically /dev/i2c-10 on Raspberry Pi 4 when dtparam=i2c_vc=on is set, or /dev/i2c-1).
Uses pure Linux /dev/i2c-* ioctl so no extra Python I2C package is required.

Examples:
    ros2 run mascot_robot focus --probe
    ros2 run mascot_robot focus --set 512
    ros2 run mascot_robot focus --auto --robot head    # sweep focus using live /head/camera/image_raw sharpness
"""
import argparse
import fcntl
import os
import sys
import time

I2C_SLAVE = 0x0703
VCM_ADDR = 0x0C
DEFAULT_BUSES = (10, 11, 0, 1, 22)
MIN_FOCUS = 0
MAX_FOCUS = 1023


def pack_vcm_value(value):
    """Encode 10-bit focus value (0..1023) into the 2-byte DW9714 / Arducam B0176 VCM command."""
    v = max(MIN_FOCUS, min(MAX_FOCUS, int(round(value))))
    return bytes([(v >> 4) & 0x3F, (v << 4) & 0xF0])


class VcmFocuser:
    """Direct Linux i2c-dev writer for Arducam B0176 motorized focus (address 0x0c)."""

    def __init__(self, bus=None, address=VCM_ADDR):
        self.address = address
        self.bus = self.probe(address) if bus is None else int(bus)
        if self.bus is None:
            raise RuntimeError(
                'No Arducam B0176 VCM found at I2C 0x0c on buses '
                f'{DEFAULT_BUSES}. Check dtparam=i2c_vc=on in /boot/firmware/config.txt, '
                'ribbon cable seating, and i2c group membership.'
            )
        self.value = None

    @staticmethod
    def _write_raw(bus, address, payload):
        fd = os.open(f'/dev/i2c-{bus}', os.O_RDWR)
        try:
            fcntl.ioctl(fd, I2C_SLAVE, address)
            os.write(fd, payload)
        finally:
            os.close(fd)

    @classmethod
    def probe(cls, address=VCM_ADDR, buses=DEFAULT_BUSES):
        """Return the first I2C bus index where address responds, or None."""
        for b in buses:
            path = f'/dev/i2c-{b}'
            if not os.path.exists(path):
                continue
            try:
                fd = os.open(path, os.O_RDWR)
                try:
                    fcntl.ioctl(fd, I2C_SLAVE, address)
                    os.read(fd, 1)
                    return b
                finally:
                    os.close(fd)
            except OSError:
                continue
        return None

    def set(self, value):
        v = max(MIN_FOCUS, min(MAX_FOCUS, int(round(value))))
        self._write_raw(self.bus, self.address, pack_vcm_value(v))
        self.value = v
        return v


def sharpness_score(rgb, roi_frac=0.5):
    """Laplacian variance of the central ROI (higher = sharper focus)."""
    import cv2
    h, w = rgb.shape[:2]
    dh, dw = int(h * (1.0 - roi_frac) / 2), int(w * (1.0 - roi_frac) / 2)
    crop = rgb[dh:h - dh, dw:w - dw]
    gray = cv2.cvtColor(crop, cv2.COLOR_RGB2GRAY) if crop.ndim == 3 else crop
    return float(cv2.Laplacian(gray, cv2.CV_64F).var())


def autofocus_ros(focuser, robot='head', settle_s=0.25, coarse_step=60, fine_step=15, roi_frac=0.5):
    """Sweep focus coarse-to-fine against live /<robot>/camera/image_raw and set the sharpest value."""
    import rclpy
    from mascot_base.ros_io import rgb_of
    from rclpy.node import Node
    from sensor_msgs.msg import Image

    rclpy.init()
    node = Node('focus_helper')
    latest = {'img': None, 'n': 0}

    def on_img(msg):
        latest['img'] = msg
        latest['n'] += 1

    node.create_subscription(Image, f'/{robot}/camera/image_raw', on_img, 2)

    def measure_at(val):
        focuser.set(val)
        t0 = time.monotonic()
        n0 = latest['n']
        while time.monotonic() - t0 < settle_s:
            rclpy.spin_once(node, timeout_sec=0.02)
        n1 = latest['n']
        deadline = time.monotonic() + 2.0
        while latest['n'] == n1 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
        if latest['img'] is None or latest['n'] == n0:
            raise RuntimeError(f'No frames received on /{robot}/camera/image_raw')
        return sharpness_score(rgb_of(latest['img']), roi_frac=roi_frac)

    try:
        print(f'Waiting for /{robot}/camera/image_raw ...', flush=True)
        deadline = time.monotonic() + 5.0
        while latest['img'] is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if latest['img'] is None:
            raise RuntimeError(f'Timed out waiting for /{robot}/camera/image_raw')

        best_val, best_score = 0, -1.0
        print('Coarse sweep:', flush=True)
        for v in range(0, MAX_FOCUS + 1, coarse_step):
            s = measure_at(v)
            print(f'  focus={v:4d}  sharpness={s:8.1f}', flush=True)
            if s > best_score:
                best_val, best_score = v, s

        lo = max(MIN_FOCUS, best_val - coarse_step)
        hi = min(MAX_FOCUS, best_val + coarse_step)
        print(f'Fine sweep [{lo}..{hi}]:', flush=True)
        for v in range(lo, hi + 1, fine_step):
            s = measure_at(v)
            print(f'  focus={v:4d}  sharpness={s:8.1f}', flush=True)
            if s > best_score:
                best_val, best_score = v, s

        focuser.set(best_val)
        print(f'Selected best focus={best_val} (sharpness={best_score:.1f}) on i2c-{focuser.bus}', flush=True)
        return best_val, best_score
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv=None):
    ap = argparse.ArgumentParser(description='Arducam B0176 VCM focus controller')
    ap.add_argument('--bus', type=int, default=None, help='I2C bus number (auto-probe if omitted)')
    ap.add_argument('--probe', action='store_true', help='Probe for Arducam B0176 VCM at 0x0c and exit')
    ap.add_argument('--set', dest='set_val', type=int, default=None, help='Set focus value (0..1023)')
    ap.add_argument('--auto', action='store_true', help='Autofocus against live /<robot>/camera/image_raw')
    ap.add_argument('--robot', default='head', help='Robot namespace for --auto (default: head)')
    ap.add_argument('--roi', type=float, default=0.5, help='Central ROI fraction for sharpness (default: 0.5)')
    args = ap.parse_args(argv)

    if args.probe:
        bus = VcmFocuser.probe() if args.bus is None else VcmFocuser.probe(buses=(args.bus,))
        if bus is None:
            print('NOT FOUND: no VCM at 0x0c (check dtparam=i2c_vc=on and camera ribbon)')
            sys.exit(1)
        print(f'FOUND: Arducam VCM at /dev/i2c-{bus} (0x0c)')
        return

    try:
        focuser = VcmFocuser(bus=args.bus)
    except Exception as e:
        print(f'ERROR: {e}', file=sys.stderr)
        sys.exit(1)

    if args.set_val is not None:
        v = focuser.set(args.set_val)
        print(f'Set focus={v} on /dev/i2c-{focuser.bus}')
        return
    if args.auto:
        autofocus_ros(focuser, robot=args.robot, roi_frac=args.roi)
        return

    ap.print_help()


if __name__ == '__main__':
    main()
