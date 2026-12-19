"""What the RPLIDAR C1 sees of boxes, the tower, robots and clutter: scans in random worlds, every return labelled with
what it hit, for designing and scoring lidar box candidates.

Each world (worldgen, some boxes lying) is settled, then the docked train is moved to random free spots; at each spot
all three robots scan with the bridge's model (mascot_sim.lidar_dirs / lidar_ranges: each unit's zero error and
scan-field flatness, noise, 15 mm steps, dropouts). Per scan: ranges, per-beam labels, the lidar's pose, and for every
standing object whether it is in the line of sight of an ideal flat scan (the box is there to be seen) and how many
returns it got.

    python simulation/source/lidar_data.py --worlds 200 --spots 8 --out ~/mascot_data/lidar      # writes scans.npz, objects.json
    python simulation/source/lidar_data.py --report ~/mascot_data/lidar
"""
import argparse, json, math, multiprocessing as mp, sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1].parent / 'ros2/src/mascot_base'))
N = 500                                   # rays per turn (C1 at 10 Hz)
KINDS = ('none', 'floor', 'wall', 'box', 'tower', 'robot', 'chair', 'table', 'bag', 'post')


def labels(m, w):
    """geom id -> (kind index, object index): boxes by their index in w['boxes'], clutter by w['obstacles']."""
    out = np.zeros((m.ngeom, 2), np.int16)
    for g in range(m.ngeom):
        n = m.geom(g).name or ''
        if m.geom_group[g] == 1:
            k, i = 'robot', 0
        elif n == 'floor':
            k, i = 'floor', 0
        elif n.startswith('wall'):
            k, i = 'wall', 0
        elif n.startswith('box'):
            k, i = 'box', int(n[3:].split('_')[0])
        elif n.startswith('tower'):
            k, i = 'tower', 0
        elif n.startswith('obs'):
            i = int(n[3:].split('_')[0])
            k = w['obstacles'][i]['kind']
        else:
            k, i = 'none', 0
        out[g] = KINDS.index(k), i
    return out


def free_spot(w, g, tries=400):
    """A pose (x, y, heading) for the train's head where the whole train stands clear of everything."""
    sx, sy = w['arena']['size']
    things = [(b['x'], b['y'], 0.10 + 0.05 * b['tier']) for b in w['boxes']] + [(w['tower']['x'], w['tower']['y'], 0.06)]
    things += [(o['x'], o['y'], {'chair': 0.30, 'table': 0.70}.get(o['kind'], 0.22)) for o in w['obstacles']]
    for _ in range(tries):
        h = g.uniform(-math.pi, math.pi)
        x, y = g.uniform(-sx / 2 + 0.5, sx / 2 - 0.5), g.uniform(-sy / 2 + 0.5, sy / 2 - 0.5)
        pts = [(x - i * 0.15 * math.cos(h), y - i * 0.15 * math.sin(h)) for i in range(3)]
        if all(abs(px) < sx / 2 - 0.25 and abs(py) < sy / 2 - 0.25 for px, py in pts) and \
           all(math.hypot(px - a, py - b) > r + 0.14 for px, py in pts for a, b, r in things):
            return x, y, h
    return None


def world_scans(job):
    seed, spots, repeats = job
    import mujoco
    import mascot_sim as S
    import worldgen as WG
    from mascot_base.robot import CAD_NAME
    w = WG.generate(seed, lying=0.3)
    m, d, _ = S.build_world(w)
    g = np.random.default_rng(90_000 + seed)
    lab = labels(m, w)
    for _ in range(int(0.5 / m.opt.timestep)):          # settle: robots onto their skids, boxes still
        mujoco.mj_step(m, d)
    for i, b in enumerate(w['boxes']):                    # the truth is where each box stands now, not where it was put
        bid = m.body(f'box{i}').id
        b['x'], b['y'] = round(float(d.xpos[bid][0]), 4), round(float(d.xpos[bid][1]), 4)
        b['upright'] = bool(d.xpos[bid][2] > 0.04)
    robots = list(w['robots'])
    base = {r: m.body(CAD_NAME[r]).id for r in robots}
    qadr = {r: m.jnt_qposadr[m.body_jntadr[base[r]]] for r in robots}
    q0 = d.qpos.copy()
    h0 = w['robots']['head']
    x0, y0, yaw0 = h0['x'], h0['y'], math.radians(h0['heading_deg'])
    group = np.array([1, 1, 0, 0, 0, 0], np.uint8)
    out = []
    for k in range(spots):
        d.qpos[:] = q0
        if k:                                             # the settled train, moved rigidly to a free spot
            p = free_spot(w, g)
            if p is None:
                continue
            dyaw = p[2] - yaw0
            c, s = math.cos(dyaw), math.sin(dyaw)
            qz = np.array([math.cos(dyaw / 2), 0, 0, math.sin(dyaw / 2)])
            for r in robots:
                a = qadr[r]
                dx, dy = q0[a] - x0, q0[a + 1] - y0
                d.qpos[a:a + 2] = p[0] + c * dx - s * dy, p[1] + s * dx + c * dy
                qq = np.empty(4)
                mujoco.mju_mulQuat(qq, qz, q0[a + 3:a + 7])
                d.qpos[a + 3:a + 7] = qq
        mujoco.mj_forward(m, d)
        for r in robots:
            cfg, site = w['robots'][r], m.site(f'{CAD_NAME[r]}_lidar').id
            R_, pos = d.site_xmat[site].reshape(3, 3), d.site_xpos[site].copy()
            dist, gid = np.empty(N), np.empty(N, np.int32)
            dirs = S.lidar_dirs(N, cfg['lidar_yaw_error_deg'], cfg['lidar_cone_deg']) @ R_.T
            mujoco.mj_multiRay(m, d, pos, dirs.ravel(), group, 1, base[r], gid, dist, None, N, 12.0)
            lb0 = np.where(gid[:, None] >= 0, lab[np.maximum(gid, 0)], 0)
            # a level reference scan 25 mm lower (below every standing box's top, above the lying ones): is a standing
            # thing in the line of sight? (independent of the unit's flatness and the robot's tilt)
            yaw_l = math.atan2(R_[1, 0], R_[0, 0]) + math.pi + math.radians(cfg['lidar_yaw_error_deg'])
            aa = np.linspace(-math.pi, math.pi, N, endpoint=False) + yaw_l
            flat = np.stack([np.cos(aa), np.sin(aa), np.zeros(N)], 1)
            fd, fg = np.empty(N), np.empty(N, np.int32)
            mujoco.mj_multiRay(m, d, pos - [0, 0, 0.025], flat.ravel(), group, 1, base[r], fg, fd, None, N, 12.0)
            fl = np.where(fg[:, None] >= 0, lab[np.maximum(fg, 0)], 0)
            yaw = math.atan2(R_[1, 0], R_[0, 0]) + math.pi                     # laser x = -x_module
            for rep_ in range(repeats):                                         # scans from a robot standing still
                rng = S.lidar_ranges(dist, g, dropout=w['sensors']['lidar']['dropout'])
                lb = lb0.copy()
                lb[~np.isfinite(rng)] = 0
                out.append(dict(world=seed, spot=k, robot=r, rep=rep_, cone=cfg['lidar_cone_deg'], pos=pos.tolist(), yaw=yaw,
                                ranges=rng.astype(np.float32), label=lb.astype(np.int16), flat_label=fl.astype(np.int16),
                                flat_range=np.where(fd < 0, np.inf, fd).astype(np.float32)))
    objs = dict(boxes=w['boxes'], tower=w['tower'], obstacles=w['obstacles'], arena=w['arena'])
    return seed, out, objs


def generate(a):
    import os
    os.environ.setdefault('MUJOCO_GL', 'egl')
    out = Path(a.out).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    scans, objs = [], {}
    with mp.get_context('spawn').Pool(a.workers) as pool:
        for seed, sc, ob in pool.imap_unordered(world_scans, [(a.first + i, a.spots, a.repeats) for i in range(a.worlds)]):
            scans += sc
            objs[seed] = ob
    keys = ('world', 'spot', 'robot', 'rep', 'cone', 'pos', 'yaw')
    np.savez_compressed(out / 'scans.npz', ranges=np.stack([s['ranges'] for s in scans]), label=np.stack([s['label'] for s in scans]),
                        flat_label=np.stack([s['flat_label'] for s in scans]), flat_range=np.stack([s['flat_range'] for s in scans]))
    (out / 'scans.json').write_text(json.dumps([{k: s[k] for k in keys} for s in scans]))
    (out / 'objects.json').write_text(json.dumps(objs))
    print(f'{len(scans)} scans from {len(objs)} worlds -> {out}')


def report(path):
    """How many returns each standing thing gets, by kind and range, and how the unit's flatness decides it."""
    P = Path(path).expanduser()
    z = np.load(P / 'scans.npz')
    meta, objs = json.loads((P / 'scans.json').read_text()), json.loads((P / 'objects.json').read_text())
    rows = []                                             # (kind, tier/upright tag, range, |cone|, cone, returns)
    for s, (rg, lb, fl, fr) in enumerate(zip(z['ranges'], z['label'], z['flat_label'], z['flat_range'])):
        mt, ob = meta[s], objs[str(meta[s]['world'])]
        if mt.get('rep', 0):
            continue                                      # repeats: the first scan per spot is enough here
        px, py = mt['pos'][:2]
        things = [('box', i, b) for i, b in enumerate(ob['boxes'])] + [('tower', 0, ob['tower'])]
        for kind, i, o in things:
            kid = KINDS.index(kind)
            seen_flat = (fl[:, 0] == kid) & (fl[:, 1] == i)
            if not seen_flat.any() and not (kind == 'box' and not o['upright']):
                continue                                  # hidden behind something even for an ideal flat scan
            tag = 'tower' if kind == 'tower' else f"tier{o['tier']} {'standing' if o['upright'] else 'lying'}"
            rng = math.hypot(o['x'] - px, o['y'] - py)
            n = int(((lb[:, 0] == kid) & (lb[:, 1] == i)).sum())
            rows.append((tag, rng, abs(mt['cone']), mt['cone'], n, bool(seen_flat.any())))
    tags = sorted({r[0] for r in rows})
    bins = ((0.2, 0.5), (0.5, 1.0), (1.0, 1.5), (1.5, 2.0), (2.0, 3.0), (3.0, 4.0))
    for need in (1, 2):
        print(f'{len(z["ranges"])} scans. Share of scans in which a thing in the line of sight gets >= {need} return(s), by range (m):')
        print('  ' + ' ' * 18 + ''.join(f'{lo:.1f}-{hi:.1f}'.rjust(11) for lo, hi in bins))
        for t in tags:
            R = [r for r in rows if r[0] == t and (r[5] or 'lying' in t)]
            cells = []
            for lo, hi in bins:
                b = [r for r in R if lo <= r[1] < hi]
                cells.append(f'{100 * np.mean([r[4] >= need for r in b]):5.0f}%({len(b):4d})' if b else ' ' * 11)
            print(f'  {t:18s}' + ''.join(c.rjust(11) for c in cells))
    lb_all, rg_all = z['label'][:, :, 0], z['ranges']
    fin = np.isfinite(rg_all)
    print('Returns by what they hit (all scans): ' + ', '.join(f'{k} {100 * np.mean(lb_all[fin] == i):.1f}%' for i, k in enumerate(KINDS) if np.any(lb_all[fin] == i)))
    fl = fin & (lb_all == KINDS.index('floor'))
    if fl.any():
        cones = np.array([mt['cone'] for mt in meta])[:, None].repeat(N, 1)
        print(f'Floor returns: in {np.mean(fl.any(1)) * 100:.0f}% of scans; cone of those units {np.percentile(cones[fl], [0, 50, 100]).round(2)} deg; '
              f'range {np.percentile(rg_all[fl], [0, 50, 100]).round(2)} m')
    print('Flatness (the unit\'s cone, + up) decides the low ones; tier 1 standing (top 5.2 mm above the scan plane) and lying boxes:')
    for t in [x for x in tags if x.startswith('tier1 standing') or 'lying' in x or x == 'tower']:
        R = [r for r in rows if r[0] == t]
        for lo_c, hi_c in ((-1.5, -0.8), (-0.8, -0.3), (-0.3, 0.3), (0.3, 0.8), (0.8, 1.5)):
            line = []
            for lo, hi in bins:
                b = [r for r in R if lo <= r[1] < hi and lo_c <= r[3] < hi_c]
                line.append(f'{100 * np.mean([r[4] >= 2 for r in b]):4.0f}%' if len(b) >= 5 else '    -')
            print(f'  {t:16s} cone {lo_c:+.1f}..{hi_c:+.1f}: ' + '  '.join(line))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--worlds', type=int, default=200)
    ap.add_argument('--first', type=int, default=0)
    ap.add_argument('--spots', type=int, default=8)
    ap.add_argument('--repeats', type=int, default=1, help='scans per robot per spot (noise and dropouts differ)')
    ap.add_argument('--workers', type=int, default=12)
    ap.add_argument('--out', default='~/mascot_data/lidar')
    ap.add_argument('--report', help='report on a written set instead')
    a = ap.parse_args()
    report(a.report) if a.report else generate(a)
