import numpy as np

from mascot_base.robot import TAG_XYZ
from mascot_perception.camera import FloorCamera
from mascot_perception.tags import TAG_CODE_M, docked_yaw, floor_tilt, square

K = np.array([[1000.0, 0.0, 640.0], [0.0, 1000.0, 480.0], [0.0, 0.0, 1.0]])


def _corners(cam, centre, x_axis, y_axis, size):
    s = square(size)[:, :2]
    return cam.pixel(np.asarray(centre) + s[:, :1] * np.asarray(x_axis) + s[:, 1:] * np.asarray(y_axis))


def test_a_floor_tag_gives_the_mounts_roll_and_pitch():
    cam = FloorCamera(K, mount_rpy_deg=(0.7, -1.2, 0.0))
    c = _corners(cam, (0.45, 0.05, 0.0), (0.0, -1.0, 0.0), (1.0, 0.0, 0.0), 0.06)   # flat, facing up, 6 cm
    roll, pitch = floor_tilt(c, K, 0.06)
    assert abs(roll - 0.7) < 0.05 and abs(pitch + 1.2) < 0.05


def test_the_docked_leaders_tag_gives_the_mounts_yaw():
    cam = FloorCamera(K, mount_rpy_deg=(0.7, -1.2, 1.5))
    centre = (0.150 + TAG_XYZ[0], TAG_XYZ[1], TAG_XYZ[2])                          # the leader's rear tag, facing back
    c = _corners(cam, centre, (0.0, -1.0, 0.0), (0.0, 0.0, 1.0), TAG_CODE_M)
    assert abs(docked_yaw(c, K, 0.7, -1.2) - 1.5) < 0.05
