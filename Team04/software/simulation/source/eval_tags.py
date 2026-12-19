"""Score mascot_perception.tags.leader_pose on a perception_data.py 'dock' set: the leader's pose from its docking tag
against the truth, by gap, for tags wholly in view, partly hidden, or out of view.

    python simulation/source/eval_tags.py ~/mascot_data/dock [--calib calib.json | --calibrated]
"""
import argparse, json, math, sys
from pathlib import Path
import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1].parent / 'ros2/src/mascot_base'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1].parent / 'ros2/src/mascot_perception'))
from mascot_base.robot import TAG_IDS                                          # noqa: E402
from mascot_perception.camera import FloorCamera                               # noqa: E402
from mascot_perception.tags import find, leader_pose                           # noqa: E402

BINS = ((-5, 50), (50, 100), (100, 200), (200, 310))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('data')
    ap.add_argument('--calibrated', action='store_true', help="use each camera's true mount error")
    ap.add_argument('--calib', help='calib.json from eval_calibration.py')
    a = ap.parse_args()
    D = Path(a.data).expanduser()
    rows = [json.loads(l) for l in open(D / 'labels.jsonl')]
    calib = json.loads(Path(a.calib).expanduser().read_text()) if a.calib else None
    res = []
    for r in rows:
        ce = r['camera_error_deg']
        if calib and str(r['world']) not in calib:
            continue
        mount = (ce[0], -ce[1], ce[2]) if a.calibrated else tuple(calib[str(r['world'])]) if calib else (0, 0, 0)
        K = np.array([[r['fy'], 0, r['cx'] - 0.5], [0, r['fy'], r['cy'] - 0.5], [0, 0, 1]])
        cam = FloorCamera(K, mount_rpy_deg=mount)
        c = find(cv2.imread(str(D / r['image']), cv2.IMREAD_GRAYSCALE), want=TAG_IDS[r['leader'].lower()]).get(TAG_IDS[r['leader'].lower()])
        est = leader_pose(c, cam) if c is not None else None
        vis = r['tag_px'] / r['tag_px_full'] if r.get('tag_px_full') else 0
        lab = r['leader_in_follower']
        err = None if est is None else (est[0] - lab[0], est[1] - lab[1], math.degrees((est[2] - math.radians(lab[2]) + math.pi) % (2 * math.pi) - math.pi))
        res.append(dict(gap=r['gap_mm'], vis='whole' if vis > 0.95 else 'partly hidden' if r['tag_px'] else 'out of view', err=err))
    print(f'{len(res)} images, camera {"true mount" if a.calibrated else "self-calibrated" if calib else "CAD mount"}')
    for v in ('whole', 'partly hidden', 'out of view'):
        R = [x for x in res if x['vis'] == v]
        print(f'  tag {v}: found {sum(x["err"] is not None for x in R)}/{len(R)}')
    print('pose error, tag wholly in view: |x| (along) / |y| (across) mm, |yaw| deg, p50 / p90 / max')
    for lo, hi in BINS:
        E = np.array([np.abs(x['err']) for x in res if x['vis'] == 'whole' and x['err'] is not None and lo <= x['gap'] < hi])
        if len(E):
            f = lambda i, k: f'{np.percentile(E[:, i], 50) * k:.1f}/{np.percentile(E[:, i], 90) * k:.1f}/{E[:, i].max() * k:.1f}'
            print(f'  gap {lo:3d}-{hi:3d} mm ({len(E):3d}): x {f(0, 1000)}  y {f(1, 1000)}  yaw {f(2, 1)}')


if __name__ == '__main__':
    main()
