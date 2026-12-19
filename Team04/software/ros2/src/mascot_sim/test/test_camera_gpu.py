import importlib.util
import math

import numpy as np
import pytest


def test_the_gpu_camera_makes_the_cpu_cameras_image():
    """camera_gpu (2026-10-08: 1 ms a 1280x960 frame instead of 94) against cv2.remap + mascot_sim.camera_model: the same
    pixels without noise (the rounding of a sum at most 1 level off), the same noise statistics with it, set by its seed."""
    pytest.importorskip('warp')
    import cv2
    from mascot_sim.camera_gpu import Camera
    from mascot_sim.sim_bridge import find_sim_dir
    spec = importlib.util.spec_from_file_location('mascot_sim_model', find_sim_dir() / 'source/mascot_sim.py')
    S = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(S)
    h, w = 240, 320
    try:
        cam = Camera(h, w)
    except RuntimeError as e:
        pytest.skip(str(e))
    yy, xx = np.mgrid[0:h, 0:w]
    rng = np.random.default_rng(3)
    raw = np.clip(np.stack([60 + 0.4 * xx, 60 + 0.5 * yy, 90 + 60 * np.sin(xx / 7.0)], -1)
                  + rng.integers(0, 40, (h, w, 3)), 0, 255).astype(np.uint8)
    f = (h / 2) / math.tan(math.radians(40) / 2)                    # a lens as sim_bridge._lens_maps makes it
    K = np.array([[f, 0, w / 2 - 0.5], [0, f, h / 2 - 0.5], [0, 0, 1]])
    uv = np.stack(np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32)), -1).reshape(-1, 1, 2)
    src = cv2.undistortPoints(uv, K, np.array([-0.05, 0.01, 0.0, 0.0, 0.0])).reshape(-1, 2) * f + K[:2, 2]
    maps = src[:, 0].reshape(h, w).astype(np.float32), src[:, 1].reshape(h, w).astype(np.float32)
    lens = cv2.remap(raw, *maps, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    clean = dict(gain=1.202, wb=(0.964, 0.987, 1.06), blur=0.44)
    for maps_, cpu in ((None, S.camera_model(raw, rng, clean)), (maps, S.camera_model(lens, rng, clean))):
        d = cam(raw, clean, 1, maps_).astype(int) - cpu
        assert np.abs(d).max() <= 1 and (d != 0).mean() < 0.01
    noisy = dict(clean, noise=2.19, shot=0.35)
    a, b = cam(raw, noisy, 7, maps), cam(raw, noisy, 8, maps)
    assert np.array_equal(a, cam(raw, noisy, 7, maps)) and not np.array_equal(a, b)
    d = a.astype(float) - S.camera_model(lens, rng, noisy)            # two independent draws of the same noise
    x = S.camera_model(lens, rng, clean).astype(float)
    assert abs(d.mean()) < 0.05 and abs(d.std() / math.sqrt(2 * (2.19 ** 2 + 0.35 * x).mean()) - 1) < 0.03
