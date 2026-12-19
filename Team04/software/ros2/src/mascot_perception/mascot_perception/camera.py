"""The robot's camera as a floor measuring device.

The camera's height and tilt are fixed by the CAD, so a pixel that shows the floor has one floor position. The floor
frame has its origin under the drive axle's middle (base_link's origin), x forward and y left along the floor, z up.
base_link itself leans with the robot (standing on its front skids it is nose down, REST_PITCH_DEG).
"""
import copy
import math

import numpy as np

from mascot_base.robot import CAMERA_PITCH_DEG, CAMERA_XYZ, REST_PITCH_DEG

OPTICAL_TO_LINK = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])   # optical (x right, y down, z ahead)


def rot(axis, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    if axis == 'x':
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == 'y':
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def accel_tilt(ax, ay, az):
    """base_link's (pitch + nose down, roll + left side up) in deg from an accelerometer at rest (base_link axes)."""
    return math.degrees(math.atan2(-ax, math.hypot(ay, az))), math.degrees(math.atan2(ay, az))


class FloorCamera:
    """Pixels <-> floor. K: 3x3 intrinsics (OpenCV: pixel centres at integers), dist: OpenCV distortion or None.
    mount_rpy_deg: the camera's calibrated mounting error (roll about its forward axis, pitch + nose down, yaw + left).
    lean_deg: base_link's pitch to the floor (+ nose down; from the IMU at rest, or the CAD value); roll_deg: its roll
    (+ left side up): a robot standing with a skid on a tile's seam leans 1-2 deg, and at 1 m 1 deg of pitch moves a
    floor point 0.2-0.3 m."""

    def __init__(self, K, dist=None, xyz=CAMERA_XYZ, pitch_deg=CAMERA_PITCH_DEG, mount_rpy_deg=(0.0, 0.0, 0.0),
                 lean_deg=REST_PITCH_DEG, roll_deg=0.0):
        self.K = np.asarray(K, float)
        self.dist = None if dist is None or not np.any(dist) else np.asarray(dist, float)
        r, p, y = mount_rpy_deg
        R_base_opt = rot('y', pitch_deg) @ rot('z', y) @ rot('y', p) @ rot('x', r) @ OPTICAL_TO_LINK
        lean = rot('y', lean_deg) @ rot('x', roll_deg)
        self.R = lean @ R_base_opt                       # optical -> floor frame
        self.c = lean @ np.asarray(xyz, float)           # camera centre in the floor frame

    def scaled(self, s):
        """The same camera for its image resized by s (pixel centres kept: u' = (u + 0.5) s - 0.5)."""
        c = copy.copy(self)
        c.K = self.K.copy()
        c.K[0, 0], c.K[1, 1] = self.K[0, 0] * s, self.K[1, 1] * s
        c.K[0, 2], c.K[1, 2] = (self.K[0, 2] + 0.5) * s - 0.5, (self.K[1, 2] + 0.5) * s - 0.5
        return c

    def rays(self, uv):
        """(N, 2) pixels -> (N, 3) unit ray directions in the floor frame."""
        uv = np.asarray(uv, float).reshape(-1, 2)
        if self.dist is not None:
            import cv2
            n = cv2.undistortPoints(uv.reshape(-1, 1, 2), self.K, self.dist).reshape(-1, 2)
        else:
            n = (uv - self.K[:2, 2]) / np.array([self.K[0, 0], self.K[1, 1]])
        d = np.column_stack([n, np.ones(len(n))]) @ self.R.T
        return d / np.linalg.norm(d, axis=1, keepdims=True)

    def floor(self, uv):
        """(N, 2) pixels -> (N, 2) floor points (x forward, y left); NaN where the ray does not reach the floor."""
        d = self.rays(uv)
        t = np.where(d[:, 2] < -1e-6, -self.c[2] / np.minimum(d[:, 2], -1e-6), np.nan)
        return (self.c + t[:, None] * d)[:, :2]

    def pixel(self, xyz):
        """(N, 3) points in the floor frame -> (N, 2) pixels (with the lens's distortion); NaN behind the camera."""
        q = (np.asarray(xyz, float).reshape(-1, 3) - self.c) @ self.R          # optical frame
        z = np.where(q[:, 2] > 1e-9, q[:, 2], np.nan)
        if self.dist is not None:
            import cv2
            uv = cv2.projectPoints(np.nan_to_num(q).reshape(-1, 1, 3), np.zeros(3), np.zeros(3), self.K, self.dist)[0].reshape(-1, 2)
            uv[np.isnan(z)] = np.nan
            return uv
        return np.column_stack([self.K[0, 0] * q[:, 0] / z + self.K[0, 2], self.K[1, 1] * q[:, 1] / z + self.K[1, 2]])

    def height(self, uv, xy):
        """Height above the floor where the ray through each pixel passes over the floor point xy (same count)."""
        d = self.rays(uv)
        rng = np.linalg.norm(np.asarray(xy, float) - self.c[:2], axis=1)
        horiz = np.linalg.norm(d[:, :2], axis=1)
        return self.c[2] + d[:, 2] * rng / np.maximum(horiz, 1e-9)
