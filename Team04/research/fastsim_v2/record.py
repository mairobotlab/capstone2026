"""Record one fast-sim trial as a top-view video with a side panel of each module's time: moving / working while
still (look, acquire, release, couple) / standing still (plan, wait, idle). Left: arena, walls and furniture, the
explored floor (team union, shaded), boxes by tier (floor / aboard / delivered), the tower, the units as their module
letters with radio range, and the last event per set. Usage:
record.py <ckpt.pt|P0|D3p> --layout 0 --radio 1 --tiers nominal --out videos/x.mp4 [--every 2] [--fps 10]
B0's task layer (planned.Planned) with a composition chooser and an explorer (11-01): record.py planned --comp
<rule|head.pt> [--explorer explore_<u>.pt] --layouts L.json --layout 0 --radio 2 --out videos/x.mp4 (explorer none: B0's)"""
import argparse
import collections
import json
import math
import shutil
import subprocess
import tempfile
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Rectangle
import numpy as np
import torch

from decision_audit import Policy
from head_train import state_of
from ppo import TIERS
from sim import Env, System, load_layouts, HERE

SPEC = json.loads((HERE / 'systems/mascot.json').read_text())
TIER_C = {1: '#4caf50', 2: '#ff9800', 3: '#e53935'}


def pose_at(u, t):
    """The unit's pose at time t, interpolated along its motion segments (t0, t1, p0, p1); the sim itself only
    materialises poses at event boundaries (steps of 9-60 s), which is why frames must interpolate."""
    if not u.motion or t <= u.motion[0][0]:
        return (u.motion[0][2] if u.motion and t <= u.motion[0][0] else (u.x, u.y, u.th))
    for t0, t1, p0, p1 in u.motion:
        if t0 <= t <= t1:
            a = 0. if t1 <= t0 else (t - t0) / (t1 - t0);d = (p1[2] - p0[2] + math.pi) % (2 * math.pi) - math.pi
            return (p0[0] + a * (p1[0] - p0[0]), p0[1] + a * (p1[1] - p0[1]), p0[2] + a * d)
    return u.motion[-1][3] if t > u.motion[-1][1] else (u.x, u.y, u.th)


def draw(env, lay, acc, events, t_end, path, title, t=None):
    t = env.t if t is None else t
    fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
    ax = fig.add_axes([0.03, 0.05, 0.60, 0.90]);pn = fig.add_axes([0.67, 0.05, 0.31, 0.90]);pn.axis('off')
    sx, sy = lay['arena'];ax.set_xlim(-sx / 2 - .2, sx / 2 + .2);ax.set_ylim(-sy / 2 - .2, sy / 2 + .2);ax.set_aspect('equal');ax.axis('off')
    # explored floor (team union of looked cells)
    team = np.zeros_like(env.free_cells)
    for u in env.units.values():
        team |= u.know.looked
    g = env.grid;seen = team & env.free_cells
    ax.imshow(seen.T, origin='lower', extent=(-sx / 2, sx / 2, -sy / 2, sy / 2), cmap='Blues', alpha=.25, vmin=0, vmax=1.5, interpolation='nearest')
    for (x0, y0, x1, y1), tag in zip(lay['segments'], lay['seg_tags']):
        ax.plot([x0, x1], [y0, y1], color='k' if tag == 'wall' else '#795548', lw=2.5 if tag == 'wall' else 2)
    for x, y, r in lay.get('circles', []):
        ax.add_patch(Circle((x, y), r + .03, color='#795548'))
    tx, ty = env.goal_xy;ax.add_patch(Rectangle((tx - .15, ty - .15), .3, .3, color='#607d8b'));ax.text(tx, ty + .22, 'tower', ha='center', fontsize=8)
    for o, ob in enumerate(env.objects):
        x, y = ob['xy'];c = TIER_C[ob['cls']]
        if ob['state'] == 'delivered':
            continue
        if ob['state'] == 'aboard':
            car = env.units.get(ob['holder'])
            if car:
                cx, cy, _ = pose_at(car, t);ax.add_patch(Rectangle((cx - .08, cy + .18), .16, .12, color=c, alpha=.9))
            continue
        known = any(isinstance(r := u.know.objs.get(o), dict) and r['cls'] is not None for u in env.units.values())
        ax.add_patch(Rectangle((x - .11, y - .11), .22, .22, facecolor=c if known else 'none', edgecolor=c, lw=1.5, alpha=.95 if known else .6))
        ax.text(x, y - .25, f'T{ob["cls"]}', ha='center', fontsize=7, color=c)
    for uid, u in env.units.items():
        fam = uid.split(':')[0];col = '#1565c0' if fam == 'M1' else '#6a1b9a'
        if math.isfinite(env.r_comm):
            px, py, _ = pose_at(u, t);ax.add_patch(Circle((px, py), env.r_comm, fill=False, ls=':', lw=.8, color=col, alpha=.5))
        ux, uy, uth = pose_at(u, t);n = u.n;L = .33 * n;c, s = math.cos(uth), math.sin(uth)
        pts = [(ux + c * L / 2 - s * .12, uy + s * L / 2 + c * .12), (ux + c * L / 2 + s * .12, uy + s * L / 2 - c * .12),
               (ux - c * L / 2 + s * .12, uy - s * L / 2 - c * .12), (ux - c * L / 2 - s * .12, uy - s * L / 2 + c * .12)]
        ax.add_patch(Polygon(pts, closed=True, facecolor=col, alpha=.85, edgecolor='k'))
        ax.text(ux, uy, u.ut, ha='center', va='center', fontsize=9, color='w', fontweight='bold')
        ax.text(ux, uy + .30, f"{fam} {u.option['kind'] if u.option else 'idle'}", ha='center', fontsize=7, color=col)
    ax.set_title(f'{title}   t = {t:.0f} s   delivered {env.stats["delivers"]}/{env._n_truth}', fontsize=11, loc='left')
    # side panel: per module time by state
    pn.set_xlim(0, 1);pn.set_ylim(0, 1)
    pn.text(0, .97, 'module time (s)   moving | working still | standing still', fontsize=9, fontweight='bold', va='top')
    T = max(1., max(sum(v.values()) for v in acc.values()) if acc else 1.)
    for i, m in enumerate(sorted(acc)):
        y = .90 - i * .085;a = acc[m];x = 0.
        pn.text(0, y + .02, m, fontsize=9, va='bottom')
        for key, col in (('move', '#2e7d32'), ('work', '#f9a825'), ('still', '#c62828')):
            w = .62 * a[key] / T;pn.add_patch(Rectangle((.17 + x, y - .03), w, .045, color=col));x += w
        pn.text(.17 + x + .01, y - .01, f"{a['move']:.0f} | {a['work']:.0f} | {a['still']:.0f}", fontsize=7.5, va='center')
    pn.text(0, .35, 'events', fontsize=9, fontweight='bold')
    for i, e in enumerate(events[-9:]):
        pn.text(0, .31 - i * .032, e, fontsize=7.5, family='monospace')
    fig.savefig(path);plt.close(fig)


def record(pol_name, li, radio, tiers, out, every=2., fps=10, horizon=3600., layouts=None, comp=None, explorer=None):
    lay = load_layouts(layouts or HERE / 'layouts/dev_b10_6to7.5.json')[li]
    if pol_name == 'planned':                          # B0's task layer, the composition chooser, the explorer
        import explore_head
        import explore_train
        import head_train
        import planned
        ex = explore_head.Explorer(explore_train._ex(torch.load(explorer, map_location='cpu')['explore']), 'greedy') if explorer else None
        pol = planned.Planned(explore_train._comp(comp), ex)
        env = head_train.make_env(lay, 1000, radio, None, tiers)
        pol_name = f'planned {Path(comp).parent.name if comp.endswith(".pt") else comp} + {Path(explorer).parent.name if explorer else "B0 exploration"}'
    else:
        pol = Policy('learned', torch.load(pol_name, map_location='cpu')) if pol_name.endswith('.pt') else Policy(pol_name)
        env = Env(System(SPEC), lay, seed=1000, horizon=horizon, comm_range=radio, tier_override=TIERS[tiers], share_plans=True, reconfig='form')
    acc = {m: collections.Counter() for m in lay['robots']};events = [];seen_log = 0;frames = [];tmp = Path(tempfile.mkdtemp())
    comp = {f: collections.Counter() for f in sorted({m.split(':')[0] for m in lay['robots']})}
    title = f'{Path(pol_name).parent.name if pol_name.endswith(".pt") else pol_name}  layout {li}  radio {radio:g} m  {tiers}'
    fams = sorted({m.split(':')[0] for m in lay['robots']})
    k = 0;nxt = 0.
    from head_train import tick_acc
    tick_acc(env, acc)                                  # (11-03: per tick; the old count gave a whole interval the state at its start)
    while not env.done and k < 6000:
        for uid in env.decision_units():
            env.act(uid, pol.choose(env, uid, env.candidates(uid)));k += 1
        comps = {fam: '+'.join(sorted(u.ut for u in env.units.values() if u.uid.startswith(fam + ':'))) for fam in comp}
        for rec in env.log[seen_log:]:
            if rec[2] in ('FORMED', 'DECOUPLED', 'COUPLED', 'DELIVERED', 'ACQUIRED'):
                events.append(f'{rec[0]:6.0f}s {rec[1]:5s} {rec[2]:9s} {rec[3]}'[:44])
        seen_log = len(env.log)
        t0 = env.t;env.advance();dt = env.t - t0           # (advance steps to the next event: variable length)
        for fam, c in comps.items():
            comp[fam][c] += dt
        while nxt <= env.t and not env.done:              # one frame per `every` seconds of mission time, poses interpolated
            p = tmp / f'f{len(frames):05d}.png';draw(env, lay, acc, events, env.t, p, title, t=nxt);frames.append(p);nxt += every
    p = tmp / f'f{len(frames):05d}.png';draw(env, lay, acc, events, env.t, p, title + ('  DONE' if env.success else '  TIMEOUT'));frames.append(p)
    for _ in range(fps * 2):          # hold the last frame
        frames.append(p)
    out = Path(out);out.parent.mkdir(parents=True, exist_ok=True)
    lst = tmp / 'list.txt';lst.write_text(''.join(f"file '{f}'\nduration {1 / fps}\n" for f in frames))
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', str(lst), '-vf', 'format=yuv420p', '-r', str(fps), str(out)], check=True)
    shutil.rmtree(tmp)
    return dict(ok=env.success, t=env.t, frames=len(frames), out=str(out), still={m: dict(a) for m, a in acc.items()}, composition_s={f: dict(c) for f, c in comp.items()})


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('policy');ap.add_argument('--layout', type=int, default=0);ap.add_argument('--radio', type=float, default=1.)
    ap.add_argument('--tiers', default='nominal');ap.add_argument('--out', required=True);ap.add_argument('--every', type=float, default=2.);ap.add_argument('--fps', type=int, default=10)
    ap.add_argument('--layouts', default=None);ap.add_argument('--comp', default='MIX');ap.add_argument('--explorer', default=None)
    a = ap.parse_args()
    print(json.dumps(record(a.policy, a.layout, a.radio, a.tiers, a.out, a.every, a.fps, layouts=a.layouts, comp=a.comp, explorer=a.explorer), indent=1))
