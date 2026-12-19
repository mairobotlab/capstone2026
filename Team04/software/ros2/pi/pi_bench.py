#!/usr/bin/env python3
"""How fast this computer runs the work HEAD's Pi carries: run it on a Pi 4 and on the PC, compare.

    python3 software/ros2/pi/pi_bench.py               # in a shell with the workspace sourced (the mascot packages)
    python3 software/ros2/pi/pi_bench.py --worlds 3    # more 2D missions (default 2)

1. Camera, per image: boxes (objects and load_server: detect_scaled at the launch's detect_scale 0.5) and AprilTags
   (train_agent's dock watch: the full image, and a 300 x 300 window around the predicted tag). The 1280 x 960 image
   is synthetic (floor, three boxes, the tower, a tag): the cost is mostly per pixel, not per scene.
2. Mission, per decision: whole M1 missions in the 2D world (mission2d.run_2d: the real Mission code, the 2D world in
   place of the robots), each Mission.decide, Mission.perceive and Localizer.correct timed. The 2D world's clock
   charges mission.PLAN_S (4.5 s) per decision for all three: more than that on a Pi lengthens every mission.

One process, one core; on the robot the camera driver, the other nodes and DDS share the four cores.
"""
import argparse
import os
import sys
import time
import types
from pathlib import Path

os.environ.setdefault('OMP_NUM_THREADS', '1')                  # one core, as the docstring says (before numpy loads)
import cv2  # noqa: E402
import numpy as np  # noqa: E402

cv2.setNumThreads(1)

REPO = Path(__file__).resolve().parents[3]


def ms(ts):
    ts = sorted(ts)
    return f'median {1e3 * ts[len(ts) // 2]:7.1f} ms   p95 {1e3 * ts[int(0.95 * (len(ts) - 1))]:7.1f}   max {1e3 * ts[-1]:7.1f}   (n {len(ts)})'


def timed(f, n):
    out = []
    for _ in range(n):
        t = time.perf_counter()
        f()
        out.append(time.perf_counter() - t)
    return out


def image():
    """1280 x 960 RGB: a floor with noise, red/yellow/blue boxes, the green tower, a 36h11 tag (ID 10) up close."""
    rng = np.random.default_rng(0)
    img = np.clip(rng.normal(125, 12, (960, 1280, 3)), 0, 255).astype(np.uint8)
    for (x, y, w, h), c in (((200, 520, 90, 120), (190, 40, 35)), ((560, 600, 110, 90), (215, 195, 40)),
                            ((900, 480, 70, 140), (40, 60, 190)), ((1100, 380, 40, 160), (40, 160, 60))):
        img[y:y + h, x:x + w] = c
    tag = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), 10, 80)
    img[300:400, 600:700] = 255
    img[310:390, 610:690] = tag[..., None]
    return img


def camera_bench():
    from mascot_perception.boxes import detect_scaled
    from mascot_perception.camera import FloorCamera
    from mascot_perception.tags import find
    fx = 640 / np.tan(np.radians(27.0))                        # HFOV 54 deg at 1280 px
    cam = FloorCamera([[fx, 0, 639.5], [0, fx, 479.5], [0, 0, 1]])
    rgb = image()
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    assert 10 in find(gray), 'the synthetic tag was not found'
    detect_scaled(rgb, cam, 0.5)                               # warm-up
    print('camera, per image (1280 x 960):')
    print(f'  boxes, detect_scale 0.5   {ms(timed(lambda: detect_scaled(rgb, cam, 0.5), 30))}   '
          '(the skills look 3-4 times a second)')
    print(f'  boxes, detect_scale 1.0   {ms(timed(lambda: detect_scaled(rgb, cam, 1.0), 10))}')
    print(f'  tags, full image          {ms(timed(lambda: find(gray), 20))}')
    win = np.ascontiguousarray(gray[200:500, 500:800])
    print(f'  tags, 300 x 300 window    {ms(timed(lambda: find(win), 50))}')


def mission_bench(n_worlds):
    sys.path.insert(0, str(REPO / 'software/simulation/source'))
    try:
        import mascot_sim.trials  # noqa: F401  (the PC)
    except ImportError:                                        # the Pi builds no simulator package; mission_world
        sim = types.ModuleType('mascot_sim.trials')            # needs only its _sim_dir
        sim._sim_dir = lambda: REPO / 'software/simulation'
        sys.modules['mascot_sim'] = types.ModuleType('mascot_sim')
        sys.modules['mascot_sim.trials'] = sim
    os.environ.setdefault('MASCOT_BOXES', '5')                 # the user's evaluation worlds: 5 boxes, tower 1 m clear
    os.environ.setdefault('MASCOT_TOWER_CLEAR', '1.0')
    from mascot_mission import localize, mission
    from mascot_mission.mission2d import run_2d
    from mascot_mission.trials import mission_world
    times = {'decide': [], 'perceive': [], 'correct': []}
    for cls, name in ((mission.Mission, 'decide'), (mission.Mission, 'perceive'), (localize.Localizer, 'correct')):
        def wrap(f, name=name):
            def g(*a, **k):
                t = time.perf_counter()
                try:
                    return f(*a, **k)
                finally:
                    times[name].append(time.perf_counter() - t)
            return g
        setattr(cls, name, wrap(getattr(cls, name)))
    print(f'mission, M1 in the 2D world ({n_worlds} worlds, 5 boxes):')
    for seed in range(1000, 1000 + n_worlds):
        n0 = len(times['decide'])
        t = time.perf_counter()
        r = run_2d(mission_world(seed), seed, one_per_trip=True)
        print(f'  world {seed}: {r["why"] if not r["ok"] else "ok"}, {len(times["decide"]) - n0} decisions, '
              f'{time.perf_counter() - t:.0f} s wall for {r["t"]:.0f} s of mission')
    for name, ts in times.items():
        print(f'  {name:9s} {ms(ts)}')
    per = (sum(sum(ts) for ts in times.values())) / max(1, len(times['decide']))
    print(f'  per decision, all three: {per:.2f} s (the 2D clock charges mission.PLAN_S = {mission.PLAN_S} s)')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--worlds', type=int, default=2)
    a = ap.parse_args()
    print('Run it with nothing else busy: the numbers are this machine\'s, one core.')
    print(f'{os.uname().nodename}: {os.uname().machine}, Python {sys.version.split()[0]}, OpenCV {cv2.__version__}, numpy {np.__version__}')
    camera_bench()
    if a.worlds:
        mission_bench(a.worlds)


if __name__ == '__main__':
    main()
