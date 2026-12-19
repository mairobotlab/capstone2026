import numpy as np
from sensor_msgs.msg import Image

from mascot_base.ros_io import rgb_of


def _img(rgb, encoding, pad=0):
    h, w, _ = rgb.shape
    px = rgb[:, :, ::-1] if encoding == 'bgr8' else rgb
    rows = np.concatenate([px.reshape(h, 3 * w), np.zeros((h, pad), np.uint8)], axis=1)
    return Image(height=h, width=w, encoding=encoding, step=3 * w + pad, data=rows.tobytes())


def test_rgb_and_bgr_images_give_the_same_colours():
    rgb = np.random.default_rng(0).integers(0, 256, (4, 5, 3), dtype=np.uint8)
    assert np.array_equal(rgb_of(_img(rgb, 'rgb8')), rgb)                   # the simulator's
    assert np.array_equal(rgb_of(_img(rgb, 'bgr8')), rgb)                   # camera_ros's RGB888 on the robot
    assert np.array_equal(rgb_of(_img(rgb, 'bgr8', pad=4)), rgb)            # rows padded to step


def test_another_encoding_is_refused():
    rgb = np.zeros((2, 2, 3), np.uint8)
    m = _img(rgb, 'rgb8')
    m.encoding = 'yuv422'
    try:
        rgb_of(m)
    except ValueError:
        return
    raise AssertionError('accepted yuv422 as RGB')
