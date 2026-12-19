"""v3 MJ: the third set's docking-tag textures (simulation only: HEAD3 12, CHEST3 22; mascot_base.robot.TAG_IDS) as
OpenCV draws AprilTag 36h11 (the dictionary mascot_perception.tags detects), 16 px a cell, one white cell round the
8 x 8 code: the layout of make_tag_textures.py's tag36h11_<id>.png. Checked first: the same drawing reproduces the four
textures there are (10, 20 from the print files, 11, 21) pixel for pixel; then writes 12 and 22 (mascot conda env):
  python -B research/v2_20261123/v3/mj/mascot/make_tags_v3.py"""
from pathlib import Path

import cv2
import numpy as np

A = Path(__file__).resolve().parents[5] / 'software/simulation/model/assets'
D = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)


def draw(i):
    return np.pad(cv2.aruco.generateImageMarker(D, i, 8 * 16, borderBits=1), 16, constant_values=255)


for i in (10, 11, 20, 21):
    old = cv2.imread(str(A / f'tag36h11_{i}.png'), cv2.IMREAD_UNCHANGED)
    assert old.shape == draw(i).shape and (old == draw(i)).all(), i
    print(f'tag {i}: drawn = the texture there ({old.shape})')
for i in (12, 22):
    f = A / f'tag36h11_{i}.png'
    if not f.exists():
        cv2.imwrite(str(f), draw(i))
    assert (cv2.imread(str(f), cv2.IMREAD_UNCHANGED) == draw(i)).all()
    print(f'tag {i}: {f}')
