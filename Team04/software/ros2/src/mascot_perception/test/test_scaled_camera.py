import numpy as np

from mascot_perception.camera import FloorCamera

K = np.array([[1100.0, 0.0, 639.5], [0.0, 1100.0, 479.5], [0.0, 0.0, 1.0]])


def test_a_halved_image_sees_the_same_floor():
    cam, half = FloorCamera(K), FloorCamera(K).scaled(0.5)
    pts = np.array([[0.4, 0.1, 0.0], [0.8, -0.2, 0.0], [1.1, 0.05, 0.0]])
    uv, uv2 = cam.pixel(pts), half.pixel(pts)
    assert np.allclose(uv2, (uv + 0.5) * 0.5 - 0.5)                       # pixel centres kept
    assert np.allclose(half.floor(uv2), cam.floor(uv))                    # and the floor behind them the same
    assert np.allclose(cam.K, K)                                          # the original untouched
