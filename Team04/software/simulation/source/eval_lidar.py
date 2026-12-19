"""Score mascot_perception.scan (lidar box candidates) on a lidar_data.py set: recall of standing boxes and the tower by
range, tier and the unit's flatness, per scan and confirmed over the repeated scans of a spot; false candidates by what
they really are; position error.

    python simulation/source/eval_lidar.py ~/mascot_data/lidar
"""
import argparse, collections, json, math, sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1].parent / 'ros2/src/mascot_base'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1].parent / 'ros2/src/mascot_perception'))
from lidar_data import KINDS, N                                              # noqa: E402
from mascot_base.robot import LASER_XYZ                                      # noqa: E402
from mascot_perception.scan import Tracks, candidates, inside, train_rects   # noqa: E402

GATE = 0.06                    # a candidate within this of a thing's centre found it
TRAIN = ('head', 'chest', 'abdomen')
BINS = ((0.2, 1.0), (1.0, 1.5), (1.5, 2.0), (2.0, 3.0), (3.0, 4.0))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('data')
    ap.add_argument('--every', type=int, default=1, help='use every k-th world (quick looks)')
    a = ap.parse_args()
    P = Path(a.data).expanduser()
    z = dict(np.load(P / 'scans.npz'))
    meta, objs = json.loads((P / 'scans.json').read_text()), json.loads((P / 'objects.json').read_text())
    inc = 2 * math.pi / N
    hits = []                      # (tag, range, cone, found) per thing in the line of sight, per scan
    fp = collections.Counter()     # false candidates by kind
    err = []
    groups = collections.defaultdict(list)
    for s, (rg, lb, fl) in enumerate(zip(z['ranges'], z['label'], z['flat_label'])):
        mt, ob = meta[s], objs[str(meta[s]['world'])]
        if mt['world'] % a.every:
            continue
        px, py, yaw = mt['pos'][0], mt['pos'][1], mt['yaw']
        c, s_ = math.cos(yaw), math.sin(yaw)
        rects = train_rects(mt['robot'], TRAIN)
        cands = [q for q in candidates(rg, -math.pi, inc) if not inside(q['xy'] + LASER_XYZ[:2], rects)]
        world = [np.array([px + c * q['xy'][0] - s_ * q['xy'][1], py + s_ * q['xy'][0] + c * q['xy'][1]]) for q in cands]
        groups[(mt['world'], mt['spot'], mt['robot'])].append((s, world))
        things = [('tower', 0, ob['tower'])] + [('box', i, b) for i, b in enumerate(ob['boxes']) if b['upright']]
        used = set()
        for kind, i, o in things:
            kid = KINDS.index(kind)
            if not ((fl[:, 0] == kid) & (fl[:, 1] == i)).any():
                continue                                          # not in the line of sight
            tag = 'tower' if kind == 'tower' else f"tier{o['tier']}"
            ctr = np.array([o['x'], o['y']])
            d = [np.linalg.norm(w - ctr) for w in world]
            j = int(np.argmin(d)) if d else -1
            ok = j >= 0 and d[j] < GATE
            if ok:
                used.add(j)
                err.append(d[j])
            hits.append((tag, math.hypot(ctr[0] - px, ctr[1] - py), mt['cone'], ok))
        centres = [np.array([o['x'], o['y']]) for _, _, o in things]
        for j, q in enumerate(cands):
            if j in used or any(np.linalg.norm(world[j] - ctr) < GATE for ctr in centres):
                continue                                          # found something, or found it twice
            ks = collections.Counter(KINDS[int(lb[i, 0])] for i in q['idx'])
            k = ks.most_common(1)[0][0]
            if k == 'box':
                bi = collections.Counter(int(lb[i, 1]) for i in q['idx']).most_common(1)[0][0]
                k = 'lying box' if not ob['boxes'][bi]['upright'] else 'box (off centre)'
            fp[k] += 1
    n_scans = sum(mt['world'] % a.every == 0 for mt in meta)
    print(f'{n_scans} scans. Per scan: standing thing in the line of sight found (candidate within {GATE * 1000:.0f} mm of its centre), by range (m):')
    print('  ' + ' ' * 8 + ''.join(f'{lo:.1f}-{hi:.1f}'.rjust(12) for lo, hi in BINS))
    for tag in ('tier1', 'tier2', 'tier3', 'tower'):
        cells = []
        for lo, hi in BINS:
            b = [h[3] for h in hits if h[0] == tag and lo <= h[1] < hi]
            cells.append(f'{100 * np.mean(b):5.1f}%({len(b):4d})' if b else '')
        print(f'  {tag:8s}' + ''.join(x.rjust(12) for x in cells))
    print('  tier 1 by the unit\'s flatness (cone, + up):')
    for lo_c, hi_c in ((-1.5, -0.3), (-0.3, 0.3), (0.3, 1.5)):
        cells = []
        for lo, hi in BINS:
            b = [h[3] for h in hits if h[0] == 'tier1' and lo <= h[1] < hi and lo_c <= h[2] < hi_c]
            cells.append(f'{100 * np.mean(b):5.1f}%' if len(b) >= 10 else '-')
        print(f'    {lo_c:+.1f}..{hi_c:+.1f}' + ''.join(x.rjust(12) for x in cells))
    e = np.array(err) * 1000
    print(f'position error (found): p50 {np.percentile(e, 50):.0f} mm, p90 {np.percentile(e, 90):.0f} mm, max {e.max():.0f} mm')
    print(f'false candidates: {sum(fp.values()) / n_scans:.2f} per scan: ' + ', '.join(f'{k} {v / n_scans:.3f}' for k, v in fp.most_common()))
    # confirmed over the repeated scans of one spot (a robot standing still, 3 scans)
    conf_found, conf_all, conf_fp = 0, 0, 0
    for key, scans in groups.items():
        if len(scans) < 2:
            continue
        t = Tracks()
        for s, world in scans:
            t.add(world, s)
        tracks = [tr['xy'] for tr in t.confirmed()]
        mt, ob = meta[scans[0][0]], objs[str(key[0])]
        fl = z['flat_label'][scans[0][0]]
        px, py = mt['pos'][0], mt['pos'][1]
        things = [('tower', 0, ob['tower'])] + [('box', i, b) for i, b in enumerate(ob['boxes']) if b['upright'] and b['tier'] > 1]
        used = set()
        for kind, i, o in things:
            if not ((fl[:, 0] == KINDS.index(kind)) & (fl[:, 1] == i)).any() or math.hypot(o['x'] - px, o['y'] - py) > 2.0:
                continue
            ctr = np.array([o['x'], o['y']])
            d = [np.linalg.norm(tr - ctr) for tr in tracks]
            conf_all += 1
            j = int(np.argmin(d)) if d else -1
            if j >= 0 and d[j] < GATE:
                conf_found += 1
                used.add(j)
        conf_fp += len(tracks) - len(used)
    print(f'confirmed over a spot\'s scans (2 of 3): tier 2/3 and tower within 2 m found {conf_found}/{conf_all} '
          f'({100 * conf_found / max(1, conf_all):.2f}%); other confirmed tracks {conf_fp / len(groups):.2f} per spot')


if __name__ == '__main__':
    main()
