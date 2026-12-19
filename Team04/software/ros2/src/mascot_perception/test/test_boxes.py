import math

import cv2
import numpy as np

from mascot_perception.boxes import detect
from mascot_perception.camera import FloorCamera

K = np.array([[1256.0, 0, 639.5], [0, 1256.0, 479.5], [0, 0, 1]])


def draw_box(img, cam, cx, cy, yaw, size, rgb):
    """Fill the silhouette of a box (floor frame centre, yaw, (l, w, h)) with a flat colour, faces shaded apart."""
    l, w, h = size
    c, s = math.cos(yaw), math.sin(yaw)
    corners = np.array([[cx + a * c - b * s, cy + a * s + b * c, z] for a in (-l / 2, l / 2) for b in (-w / 2, w / 2) for z in (0, h)])
    uv = cam.pixel(corners)
    hull = cv2.convexHull(uv.astype(np.float32)).astype(np.int32)
    cv2.fillConvexPoly(img, hull, rgb)


def test_floor_round_trip():
    cam = FloorCamera(K)
    pts = np.array([[0.4, 0.05, 0.0], [0.9, -0.2, 0.0], [2.0, 0.3, 0.0]])
    assert np.allclose(cam.floor(cam.pixel(pts)), pts[:, :2], atol=1e-6)


def test_standing_red_and_lying_blue_box():
    cam = FloorCamera(K)
    img = np.full((960, 1280, 3), 120, np.uint8)
    draw_box(img, cam, 0.7, 0.15, 0.3, (0.05, 0.05, 0.11), (200, 20, 20))            # tier 1 standing
    draw_box(img, cam, 0.8, -0.15, 1.2, (0.32, 0.05, 0.05), (20, 60, 200))           # tier 3 lying
    draw_box(img, cam, 0.6, 0.0, 0.0, (0.02, 0.02, 0.4), (200, 20, 20))              # a red post: not a box
    found = {d['cls']: d for d in detect(img, cam)}
    assert set(found) == {'tier1', 'tier3'}
    red, blue = found['tier1'], found['tier3']
    assert red['standing'] and not red['uncertain'] and np.linalg.norm(red['xy'] - [0.7, 0.15]) < 0.02
    assert not blue['standing'] and not blue['uncertain'] and np.linalg.norm(blue['xy'] - [0.8, -0.15]) < 0.03
    assert abs(math.degrees(math.acos(abs(blue['axis'] @ [math.cos(1.2), math.sin(1.2)])))) < 3


def test_a_lying_box_in_the_shade():
    """A dim room, the face turned from the light: as dark as V 16 (under the class's floor), still saturated."""
    cam = FloorCamera(K)
    img = np.full((960, 1280, 3), 60, np.uint8)
    draw_box(img, cam, 0.8, 0.05, 0.8, (0.32, 0.05, 0.05), (2, 8, 16))
    found = {d['cls']: d for d in detect(img, cam)}
    assert set(found) == {'tier3'} and not found['tier3']['standing'] and not found['tier3']['uncertain']
