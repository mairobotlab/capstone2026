"""Where a carrier can start LoadBox at a box (B0's load goal in the fast simulator): plan.facing, the skill's
precondition as B0 plans it -- HEAD faces the box from 0.45-0.85 m within 12 deg, the box has room to fall and the
train to drive over it and back up LOAD_BACK, the line within LoadBox's face limit of a face (a lying box: along its
axis). The fast simulator's own check (a 1.5 m strip at one standoff, three lines per face) was stricter: 6-12 % of
the MuJoCo-distribution layouts had a box no carrier could approach although B0's loadability rule had admitted them
and B0 loaded them in 2D (dev 42012, 42023: every controller timed out; 10-31).

Generated with B0's own code (python reach.py --layouts L.json ...): per layout, for each box and each carrier
(2, 3 modules), the headings (toward the box, 5 deg apart) from which B0's goal holds on the static map (walls,
furniture, the tower) -> layout['approach']. The fast simulator then checks only the boxes still on the floor along
those lines (Env.approaches). Usage: reach.py --layouts L.json [...] [--procs 4]"""
import argparse
import json
import math
import sys
from multiprocessing import Pool

import numpy as np

import ring

N = 72                                                # line headings tried (5 deg)
DIST = (0.45, 0.55, 0.65, 0.75, 0.85)                 # HEAD to the box (plan.facing near..far)


def layout_approach(lay):
    mission, plan, grid = ring._b0()
    from mascot_mission.sim2d import BOX_LEN
    sx, sy = lay['arena']
    g = grid.Grid(half=max(sx, sy) / 2 + 0.6)
    c = g.origin[0] + (np.arange(g.n) + 0.5) * g.res
    X, Y = np.meshgrid(c, c, indexing='ij')
    g.seen[:] = (np.abs(X) < sx / 2) & (np.abs(Y) < sy / 2)
    objs = []
    for (x0, y0, x1, y1) in lay['segments']:
        k = max(1, int(math.dist((x0, y0), (x1, y1)) / 0.015))
        objs += [(x0 + (x1 - x0) * i / k, y0 + (y1 - y0) * i / k, 0.01) for i in range(k + 1)]
    objs += [(x, y, r) for x, y, r in lay['circles']] + [(lay['tower'][0], lay['tower'][1], 0.06)]
    h0 = lay['robots']['M1:H']
    A = np.repeat(np.arange(N) * 2 * math.pi / N, len(DIST));D = np.tile(np.array(DIST), N)
    out = {}
    for n in (2, 3):
        P = plan.Planner(g, plan.Body(n))
        P.search((h0[0], h0[1], h0[2]), lambda p, X_, Y_, A_: np.zeros(X_.shape, bool), objs)     # (its maps only)
        h = P.body.head_offset();per = []
        for b in lay['boxes']:
            xy = (b['x'], b['y']);L = BOX_LEN[b['tier']]
            goal = (plan.facing(xy, L, face=b.get('yaw', 0.) % (math.pi / 2)) if b.get('upright', True)
                    else plan.facing(xy, L, axis=b.get('yaw', 0.) % math.pi))
            px, py = xy[0] - (D + h) * np.cos(A), xy[1] - (D + h) * np.sin(A)
            cost = np.asarray(goal(P, px, py, A), float)
            ok = np.isfinite(cost).reshape(N, len(DIST)).any(1)
            per.append([round(float(a), 4) for a in np.arange(N)[ok] * 2 * math.pi / N])
        out[str(n)] = per
    return out


def main():
    ap = argparse.ArgumentParser();ap.add_argument('--layouts', nargs='+', required=True);ap.add_argument('--procs', type=int, default=4)
    a = ap.parse_args()
    for f in a.layouts:
        d = json.load(open(f))
        with Pool(a.procs) as p:
            R = p.map(layout_approach, d['layouts'], chunksize=8)
        for l, r in zip(d['layouts'], R):
            l['approach'] = r
        json.dump(d, open(f, 'w'), separators=(',', ':'))
        none = sum(any(not a2 and not a3 for a2, a3 in zip(r['2'], r['3'])) for r in R)
        print(f, len(R), 'layouts; a box no carrier can start LoadBox at:', none,
              '| headings per box (2 / 3 modules) median', np.median([len(x) for r in R for x in r['2']]), '/', np.median([len(x) for r in R for x in r['3']]))


if __name__ == '__main__':
    sys.exit(main())
