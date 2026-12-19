"""The camera's lens, blur, exposure and noise on the GPU (NVIDIA Warp), as sim_bridge does them on the CPU with
cv2.remap and then mascot_sim.camera_model. On the CPU they take 11 + 83 ms of a 1280x960 frame, and the bridge, whose
single thread sets the simulation's pace, makes 30 frames a simulated second. On an RTX 4090 they take about 1 ms
(2026-10-08).

The arithmetic is the CPU path's:
- cv2.remap's bilinear sampling at 1/32 px, BORDER_REPLICATE, rounded to 8 bits;
- cv2.GaussianBlur's kernel for float images (8 sigma + 1 taps, BORDER_REFLECT_101);
- gain x white balance, read + shot noise, rounding.

The noise is counter-based, so a frame's noise is set by its seed. The bridge draws one seed per frame from the
world's generator."""
import numpy as np
import warp as wp

wp.config.quiet = True


@wp.func
def reflect101(i: int, n: int):
    if i < 0:
        i = -i
    if i >= n:
        i = 2 * n - 2 - i
    return i


@wp.kernel
def remap(src: wp.array3d(dtype=wp.uint8), mx: wp.array2d(dtype=wp.float32), my: wp.array2d(dtype=wp.float32),
          dst: wp.array3d(dtype=wp.uint8)):
    y, x, c = wp.tid()
    h = src.shape[0]
    w = src.shape[1]
    X = int(wp.round(mx[y, x] * 32.0))
    Y = int(wp.round(my[y, x] * 32.0))
    x0 = int(wp.floor(float(X) / 32.0))
    y0 = int(wp.floor(float(Y) / 32.0))
    ax = float(X - x0 * 32) / 32.0
    ay = float(Y - y0 * 32) / 32.0
    xa = wp.clamp(x0, 0, w - 1)
    xb = wp.clamp(x0 + 1, 0, w - 1)
    ya = wp.clamp(y0, 0, h - 1)
    yb = wp.clamp(y0 + 1, 0, h - 1)
    top = (1.0 - ax) * float(src[ya, xa, c]) + ax * float(src[ya, xb, c])
    bottom = (1.0 - ax) * float(src[yb, xa, c]) + ax * float(src[yb, xb, c])
    dst[y, x, c] = wp.uint8(int((1.0 - ay) * top + ay * bottom + 0.5))


@wp.kernel
def blur_x(src: wp.array3d(dtype=wp.uint8), k: wp.array(dtype=wp.float32), dst: wp.array3d(dtype=wp.float32)):
    y, x, c = wp.tid()
    r = (k.shape[0] - 1) // 2
    s = float(0.0)
    for i in range(k.shape[0]):
        s += k[i] * float(src[y, reflect101(x + i - r, src.shape[1]), c])
    dst[y, x, c] = s


@wp.kernel
def expose(src: wp.array3d(dtype=wp.float32), k: wp.array(dtype=wp.float32), mul: wp.vec3, n2: float, shot: float,
           seed: int, dst: wp.array3d(dtype=wp.uint8)):
    y, x, c = wp.tid()
    r = (k.shape[0] - 1) // 2
    v = float(0.0)
    for i in range(k.shape[0]):
        v += k[i] * src[reflect101(y + i - r, src.shape[0]), x, c]
    v *= mul[c]
    if n2 > 0.0 or shot > 0.0:
        state = wp.rand_init(seed, (y * src.shape[1] + x) * 3 + c)
        v += wp.randn(state) * wp.sqrt(n2 + shot * wp.max(v, 0.0))
    dst[y, x, c] = wp.uint8(int(wp.clamp(v + 0.5, 0.0, 255.0)))


def gaussian(sigma):
    """cv2.getGaussianKernel(cvRound(8 sigma + 1) | 1, sigma, CV_32F), as cv2.GaussianBlur makes it for float images."""
    if sigma <= 0:
        return np.ones(1, np.float32)
    x = np.arange(int(np.rint(sigma * 8 + 1)) | 1, dtype=np.float64)
    t = np.exp(-0.5 / (sigma * sigma) * (x - x[-1] / 2) ** 2).astype(np.float32)
    return (t * (1.0 / t.astype(np.float64).sum())).astype(np.float32)


class Camera:
    """camera(raw, model, seed, maps) -> the image as the bridge publishes it. raw: the render (h x w x 3 uint8);
    model: camera_model's dict; maps: the lens's cv2.remap maps (x, y) or None; seed: this frame's noise.
    Raises without a CUDA device."""

    def __init__(self, h, w, device='cuda:0'):
        wp.init()
        self.device, self.shape = wp.get_device(device), (h, w, 3)
        if not self.device.is_cuda:
            raise RuntimeError(f'{device} is not a CUDA device')
        self.src, self.lens, self.out = (wp.empty(self.shape, dtype=wp.uint8, device=self.device) for _ in range(3))
        self.tmp = wp.empty(self.shape, dtype=wp.float32, device=self.device)
        self.maps, self.kernels = {}, {}

    def __call__(self, raw, model, seed, maps=None):
        if not model and maps is None:
            return raw
        self.src.assign(raw)
        img = self.src
        if maps is not None:
            if id(maps) not in self.maps:                           # a robot's lens: its maps go up once
                self.maps[id(maps)] = (maps, *(wp.array(np.ascontiguousarray(m), device=self.device) for m in maps))
            _, mx, my = self.maps[id(maps)]
            wp.launch(remap, self.shape, inputs=[img, mx, my, self.lens], device=self.device)
            img = self.lens
        if not model:
            return img.numpy()
        sigma = float(model.get('blur', 0.0))
        if sigma not in self.kernels:
            self.kernels[sigma] = wp.array(gaussian(sigma), dtype=wp.float32, device=self.device)
        k = self.kernels[sigma]
        mul = np.float32(model.get('gain', 1.0)) * np.asarray(model.get('wb', (1, 1, 1)), np.float32)
        n, shot = model.get('noise', 0.0), model.get('shot', 0.0)
        wp.launch(blur_x, self.shape, inputs=[img, k, self.tmp], device=self.device)
        wp.launch(expose, self.shape, inputs=[self.tmp, k, wp.vec3(*(float(v) for v in mul)), float(np.float32(n * n)),
                                              float(np.float32(shot)), int(seed), self.out], device=self.device)
        return self.out.numpy()
