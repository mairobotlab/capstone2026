"""AprilTags in the camera image: the docking leader's pose, and the camera calibration.

The docking tag (36h11, a 9 mm code: ID 10 on HEAD, 20 on CHEST) is on the leader's rear inset face, facing back.
OpenCV finds its corners and solvePnP (IPPE_SQUARE) gives its pose in the camera; the calibrated camera
(camera.FloorCamera) turns that into the leader's base_link pose in the follower's floor frame (x forward, y left).
The tag's centre comes out precise, the direction its face points does not: on a 9 mm tag the two IPPE solutions
straddle the line of sight and the pick is often the wrong one (p90 7 deg at 150 mm, 15 deg at 250 mm, up to 22 deg).
But the tag is found only when seen nearly face on (the leader's posts hide it otherwise; in MuJoCo within 4.2 deg), so
the line of sight bounds the leader's yaw (CONE_DEG), and far away it is the better guess: the face's direction moves
the yaw off it by at most cone_deg(range), 5 deg within 150 mm of the tag, 1 deg from 300 mm.

Calibration (each robot, once, standing still on the floor):
  floor_tilt: a large tag printed on paper and laid flat anywhere in view. Its face is the floor, so its normal in the
              camera gives the camera's roll and pitch to the floor, wherever the sheet lies.
  docked_yaw: the robot docked behind its leader. The rod and slot hold the leader within 0.4 mm sideways, so where
              the leader's tag appears across the image gives the camera's yaw (about 0.25 deg).
"""
import math

import cv2
import numpy as np

from mascot_base.robot import TAG_CODE_M, TAG_XYZ

from .camera import FloorCamera

_DET = {}
CONE_DEG = 5.0                  # a found tag is seen within this of its face's direction


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def detector(thresh_c=7.0):
    if not hasattr(cv2.aruco, 'ArucoDetector'):          # Ubuntu 22.04's apt OpenCV (4.5.4) has the older aruco API
        raise RuntimeError(f'OpenCV {cv2.__version__} has no cv2.aruco.ArucoDetector (4.7 or later needed): '
                           'pip install "opencv-contrib-python-headless>=4.8,<4.11"')
    if thresh_c not in _DET:
        prm = cv2.aruco.DetectorParameters()
        prm.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        prm.adaptiveThreshConstant = thresh_c
        _DET[thresh_c] = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), prm)
    return _DET[thresh_c]


def find(gray, want=None):
    """{tag id: 4x2 corner pixels} in a grayscale image. want: a tag id to look for harder when the first pass misses it
    (a second pass with a low threshold constant finds a dim tag, e.g. one lit only by the room's ambient light; alone
    that setting misses more tags than it finds)."""
    out = {}
    for c in (7.0, 2.0) if want is not None else (7.0,):
        corners, ids, _ = detector(c).detectMarkers(gray)
        out.update({} if ids is None else {int(i): k.reshape(4, 2) for i, k in zip(ids.ravel(), corners)})
        if want is None or want in out:
            break
    return out


def square(size):
    h = size / 2
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], float)      # OpenCV marker corner order


def tag_pose(corners, K, size, dist=None):
    """Rotation and translation of a tag in the optical frame, or None."""
    ok, rv, tv = cv2.solvePnP(square(size), np.asarray(corners, float), np.asarray(K, float), dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    return cv2.Rodrigues(rv)[0], tv.ravel()


def sighting(corners, cam: FloorCamera):
    """The leader's docking tag in the follower's floor frame: (x, y of its centre, the leader's yaw from the tag's face,
    the leader's yaw if the tag faced the camera straight on), or None."""
    p = tag_pose(corners, cam.K, TAG_CODE_M, cam.dist)
    if p is None:
        return None
    Rt, tv = p
    d = cam.R @ tv                                           # camera -> tag centre, floor frame
    n = cam.R @ Rt @ np.array([0.0, 0.0, 1.0])               # its face normal, pointing out of the tag towards us
    return cam.c[0] + d[0], cam.c[1] + d[1], math.atan2(-n[1], -n[0]), math.atan2(d[1], d[0])   # the leader faces away from its tag


def leader_at(tx, ty, yaw, tag_xyz=TAG_XYZ):
    """The leader's base_link (x, y) from its tag's centre and its yaw (any frame)."""
    cy, sy = math.cos(yaw), math.sin(yaw)
    return tx - (cy * tag_xyz[0] - sy * tag_xyz[1]), ty - (sy * tag_xyz[0] + cy * tag_xyz[1])


def cone_deg(dist):
    """How far (deg) the tag's face may move the leader's yaw off the line of sight, seen from dist (m) away: its face's
    direction is mostly noise far away (p90 15 deg at 300-400 mm), some help near (p90 3 deg within 150 mm)."""
    return float(np.interp(dist, (0.15, 0.30), (CONE_DEG, 1.0)))


def leader_pose(corners, cam: FloorCamera, tag_xyz=TAG_XYZ):
    """The leader's base_link in the follower's floor frame: (x, y, yaw rad), from its docking tag's corners (the yaw the
    line of sight's, moved towards the face's by at most cone_deg)."""
    s = sighting(corners, cam)
    if s is None:
        return None
    tx, ty, face, los = s
    cone = math.radians(cone_deg(math.hypot(tx - cam.c[0], ty - cam.c[1])))
    yaw = los + min(cone, max(-cone, wrap(face - los)))
    return (*leader_at(tx, ty, yaw, tag_xyz=tag_xyz), yaw)


def _solve(f, x0, iters=10, h=1e-4):
    """Gauss-Newton on a few unknowns: f(x) -> residual vector."""
    x = np.array(x0, float)
    for _ in range(iters):
        r = f(x)
        J = np.column_stack([(f(x + h * e) - r) / h for e in np.eye(len(x))])
        dx = np.linalg.lstsq(J, -r, rcond=None)[0]
        x += dx
        if np.abs(dx).max() < 1e-7:
            break
    return x


def floor_tilt(corners, K, size, dist=None):
    """(roll, pitch) deg of the camera's mount error from a tag lying flat on the floor: the angles that make the tag's
    normal point straight up in the floor frame (FloorCamera's nominal tilt and lean stay)."""
    p = tag_pose(corners, K, size, dist)
    if p is None:
        return None
    up = p[0] @ np.array([0.0, 0.0, 1.0])                    # the floor normal, optical frame
    x = _solve(lambda m: (FloorCamera(K, mount_rpy_deg=(m[0], m[1], 0.0)).R @ up)[:2], (0.0, 0.0))
    return float(x[0]), float(x[1])


def docked_yaw(corners, K, roll, pitch):
    """The camera's yaw mount error (deg) from the docked leader's tag: the leader sits 150 mm dead ahead, so the tag
    centre's place across the image fixes the yaw (roll and pitch from floor_tilt first)."""
    seen = np.asarray(corners, float).mean(0)
    tag = np.array([[0.150 + TAG_XYZ[0], TAG_XYZ[1], TAG_XYZ[2]]])
    x = _solve(lambda y: FloorCamera(K, mount_rpy_deg=(roll, pitch, y[0])).pixel(tag)[0][:1] - seen[:1], (0.0,))
    return float(x[0])
