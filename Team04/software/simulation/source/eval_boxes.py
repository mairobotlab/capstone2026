"""Score mascot_perception.boxes on a perception_data.py 'boxes' set.

A detection is matched to the labelled object under most of its pixels (per-pixel label image). Reports, per class
and distance: recall of objects with at least --min-px visible pixels, wrong tier, false detections (on clutter or
nothing), standing/lying mistakes, floor position error and the axis error of lying boxes. Candidates (every
detection) and confirmed detections (not uncertain: near, whole in view, sizes agree) are counted apart: a skill acts
only on confirmed ones, so those must never be wrong. --calibrated uses each
camera's true mounting error, as a calibrated robot would; without it the CAD mount is assumed.

    python simulation/source/eval_boxes.py ~/mascot_data/boxes [--calibrated]
"""
import argparse, collections, json, math, sys
from pathlib import Path
import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1].parent / 'ros2/src/mascot_base'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1].parent / 'ros2/src/mascot_perception'))
from mascot_perception.boxes import detect                                     # noqa: E402
from mascot_perception.camera import FloorCamera                               # noqa: E402

BINS = ((0, 0.5), (0.5, 1.0), (1.0, 2.0), (2.0, 3.5))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('data')
    ap.add_argument('--calibrated', action='store_true', help='use each camera\'s true mount error')
    ap.add_argument('--calib', help='calib.json from eval_calibration.py: the mount each robot measured itself')
    ap.add_argument('--min-px', type=int, default=300)
    ap.add_argument('--show', type=int, default=0, help='print this many failure cases')
    a = ap.parse_args()
    D = Path(a.data).expanduser()
    rows = [json.loads(l) for l in open(D / 'labels.jsonl')]
    calib = json.loads(Path(a.calib).expanduser().read_text()) if a.calib else None
    seen = collections.Counter()          # (cls, bin) -> labelled objects
    hit = collections.Counter()           # (cls, bin) -> found with the right class
    wrong = collections.Counter()         # (true cls, found cls)
    fp = collections.Counter()            # found cls -> false detections (on clutter / background)
    fp_conf = collections.Counter()       # the same, among confirmed detections
    hit_conf = collections.Counter()      # (cls, bin) -> confirmed with the right class
    wrong_conf = collections.Counter()
    upright_bad = collections.Counter()
    unc = collections.Counter()
    pos_err = collections.defaultdict(list)
    axis_err, axis_conf = [], []
    fails = []
    for r in rows:
        img = cv2.cvtColor(cv2.imread(str(D / r['image'])), cv2.COLOR_BGR2RGB)
        lab = cv2.imread(str(D / r['labels']), cv2.IMREAD_GRAYSCALE)
        K = np.array([[r['fy'], 0, r['cx'] - 0.5], [0, r['fy'], r['cy'] - 0.5], [0, 0, 1]])   # render: pixel centres at +0.5
        ce = r['camera_error_deg']
        mount = (ce[0], -ce[1], ce[2]) if a.calibrated else tuple(calib[str(r['world'])]) if calib and str(r['world']) in calib else (0, 0, 0)
        if calib and str(r['world']) not in calib:
            continue                                                     # that robot could not calibrate: not scored
        cam = FloorCamera(K, mount_rpy_deg=mount)
        dets = detect(img, cam)
        objs = r['objects']
        found = {}
        for dt in dets:
            ids, cnt = np.unique(lab[dt['mask']], return_counts=True)
            j = int(ids[np.argmax(cnt)]) if len(ids) else 0
            if j == 0 or cnt.max() < 0.5 * dt['mask'].sum() or not objs[j - 1]['cls'].startswith(('tier', 'tower')):
                fp[dt['cls']] += 1
                fp_conf[dt['cls']] += not dt['uncertain']
                fails.append((r['image'], 'false', dt['cls'], objs[j - 1]['cls'] if j else 'background', dt['bbox']))
                continue
            found.setdefault(j - 1, []).append(dt)
        for i, o in enumerate(objs):
            if not o['cls'].startswith(('tier', 'tower')) or o['px'] < a.min_px:
                continue
            dist = math.hypot(*o['floor'][:2])
            b = next((k for k in BINS if k[0] <= dist < k[1]), BINS[-1])
            seen[(o['cls'], b)] += 1
            ds = found.get(i, [])
            if not ds:
                fails.append((r['image'], 'missed', o['cls'], round(dist, 2), o['bbox']))
                continue
            dt = max(ds, key=lambda x: x['px'])
            if dt['cls'] != o['cls']:
                wrong[(o['cls'], dt['cls'])] += 1
                wrong_conf[(o['cls'], dt['cls'])] += not dt['uncertain']
                fails.append((r['image'], 'wrong', o['cls'], dt['cls'], round(dist, 2)))
                continue
            hit[(o['cls'], b)] += 1
            hit_conf[(o['cls'], b)] += not dt['uncertain']
            unc[o['cls']] += dt['uncertain']
            if o['cls'] != 'tower' and dt['standing'] != o['upright']:
                upright_bad[o['cls']] += 1
                fails.append((r['image'], 'standing' if dt['standing'] else 'lying', o['cls'], round(dist, 2)))
            e = math.hypot(dt['xy'][0] - o['floor'][0], dt['xy'][1] - o['floor'][1])
            pos_err[(('standing' if o.get('upright', True) else 'lying'), b)].append(e)
            if o['cls'] != 'tower' and not o['upright'] and dt['axis'] is not None and dt['whole']:
                yaw = math.radians(o['floor'][2])
                ae = math.degrees(math.acos(min(1.0, abs(dt['axis'][0] * math.cos(yaw) + dt['axis'][1] * math.sin(yaw)))))
                axis_err.append(ae)
                if not dt['uncertain']:
                    axis_conf.append(ae)
                    if ae > 10:
                        fails.append((r['image'], 'axis', o['cls'], round(ae, 1), round(dist, 2), dt['length_m']))
    print(f'{len(rows)} images, objects with >= {a.min_px} visible px, camera {"true mount" if a.calibrated else "self-calibrated" if calib else "CAD mount"}')
    print('candidates (every detection), recall by distance:')
    for c in ('tier1', 'tier2', 'tier3', 'tower'):
        print(f'  {c}: ' + '  '.join(f'{lo}-{hi} m {hit[(c, (lo, hi))]}/{seen[(c, (lo, hi))]}' for lo, hi in BINS)
              + f'   | uncertain {unc[c]}, standing/lying wrong {upright_bad[c]}')
    print('wrong tier:', dict(wrong) or 'none', '| false candidates:', dict(fp) or 'none')
    print('confirmed, recall by distance:')
    for c in ('tier1', 'tier2', 'tier3', 'tower'):
        print(f'  {c}: ' + '  '.join(f'{lo}-{hi} m {hit_conf[(c, (lo, hi))]}/{seen[(c, (lo, hi))]}' for lo, hi in BINS))
    print('confirmed: wrong tier', {k: v for k, v in wrong_conf.items() if v} or 'none', '| false', {k: v for k, v in fp_conf.items() if v} or 'none')
    for kind in ('standing', 'lying'):
        print(f'{kind} centre error p50 / p90 (mm): ' + '  '.join(
            f'{lo}-{hi} m {np.percentile(pos_err[(kind, (lo, hi))], 50) * 1000:.0f}/{np.percentile(pos_err[(kind, (lo, hi))], 90) * 1000:.0f}'
            for lo, hi in BINS if pos_err[(kind, (lo, hi))]))
    if axis_err:
        print(f'lying axis error (whole in view) p50 / p90 / max: {np.percentile(axis_err, 50):.1f} / {np.percentile(axis_err, 90):.1f} / {max(axis_err):.1f} deg')
    if axis_conf:
        print(f'lying axis error, confirmed ({len(axis_conf)}): p50 / p90 / max {np.percentile(axis_conf, 50):.1f} / {np.percentile(axis_conf, 90):.1f} / {max(axis_conf):.1f} deg')
    for f in fails[:a.show]:
        print('  ', f)


if __name__ == '__main__':
    main()
