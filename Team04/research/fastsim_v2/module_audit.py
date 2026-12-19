"""Per-module audit: does each of the six modules (2 sets x H, C, A) explore well and spend its time well?

A docked train exploring tells nothing about how the modules would explore: only its root's camera looks and one
decision is made for three modules. So everything here is per module. For a team policy (rule or checkpoint) on dev
layouts it records, per module:
  time by role (root of its unit / carried as a member) x activity (the unit's option; IDLE),
  its looks (as root): floor cells in view, new to its set, new to everyone, already seen by another module of its
  set (redundant), already seen by itself (repeat); new-to-set cells per second it spent exploring or inspecting,
  idle with work left: seconds as root in WAIT/IDLE while its set had not yet found everything (truth),
and which objects it was the first of its set to detect (lidar) and to name (camera); per set: when its knowledge
first held 50 / 90 / 100 % of the objects named, and the goal. (Floor coverage by the camera is not a measure here: the
lidar finds things within 3 m and the camera looks only where needed; no set's camera ever saw half the floor.)
Usage: module_audit.py --policy P0|P2|P4|<ckpt.pt> [--greedy] [--tiers nominal] [--start HA+C] [--out f.json]
"""
import argparse
import collections
import json
from multiprocessing import Pool

import numpy as np

from analyse import _policy
from sim import Env, System, load_layouts, HERE

SPEC = json.loads((HERE / 'systems/mascot.json').read_text())
WORK = ('EXPLORE', 'INSPECT')


def episode(a):
    name, state, lay, seed, radio, horizon, tiers, start, plans = a[:9];reconfig = a[9] if len(a) > 9 else 'primitive'
    from ppo import TIERS
    choose = _policy(name, state)
    env = Env(System(SPEC), lay, seed=seed, horizon=horizon, comm_range=radio, tier_override=TIERS[tiers], start=start, share_plans=plans,
              reconfig=reconfig)
    free = env.free_cells;fams = sorted({m.split(':')[0] for m in lay['robots']});mods = sorted(lay['robots'])
    set_seen = {f: np.zeros_like(free) for f in fams};all_seen = np.zeros_like(free);mod_seen = {m: np.zeros_like(free) for m in mods}
    set_first = {f: np.full(free.shape, np.inf) for f in fams}
    look = {m: collections.Counter() for m in mods};time = {m: collections.Counter() for m in mods}
    idle_work = collections.Counter();done_at = {};first = collections.defaultdict(dict)   # (fam, what, o) -> (t, module)
    named_frac = {f: {} for f in fams};goal_at = {}

    def credit(u, before, what):
        f = u.uid.split(':')[0]
        for o, r in u.know.objs.items():
            if isinstance(o, int) and (what == 'detect' or r['cls'] is not None) and o not in before and (f, what, o) not in first:
                first[(f, what, o)] = (env.t, u.members[0])
    _look, _lidar = env._look, env._lidar

    def look_wrap(u, d):
        before = {o for o, r in u.know.objs.items() if r['cls'] is not None};res = _look(u, d);credit(u, before, 'name');return res

    def lidar_wrap():
        before = {w.uid: set(w.know.objs) for w in env.units.values()};_lidar()
        for w in env.units.values():
            credit(w, before.get(w.uid, set()), 'detect')
    env._look, env._lidar = look_wrap, lidar_wrap

    def on_look(u, sl, view):
        m = u.members[0];f = m.split(':')[0];v = view & free[sl]
        S, A, M = set_seen[f][sl], all_seen[sl], mod_seen[m][sl]
        look[m].update(looks=1, cells=int(v.sum()), new_set=int((v & ~S).sum()), new_all=int((v & ~A).sum()),
                       redundant=int((v & S & ~M).sum()), repeat=int((v & M).sum()))
        F = set_first[f][sl];F[v & ~S] = env.t
        S |= v;A |= v;M |= v

    def set_done(f):
        units = [w for w in env.units.values() if w.uid.split(':')[0] == f]
        named = set();goal = False
        for w in units:
            named |= {o for o, r in w.know.objs.items() if isinstance(o, int) and r['cls'] is not None}
            goal = goal or w.know.goal is not None
        return goal and len(named) >= env._n_truth

    def on_tick(e):
        for f in fams:
            if f not in done_at and set_done(f):
                done_at[f] = e.t
            n = sum(1 for o in range(e._n_truth) if any((w.know.objs.get(o) or {}).get('cls') is not None
                                                         for w in e.units.values() if w.uid.split(':')[0] == f))
            for q in (.5, .9, 1.):
                if q not in named_frac[f] and n >= q * e._n_truth - 1e-9:
                    named_frac[f][q] = e.t
            if f not in goal_at and any(w.know.goal for w in e.units.values() if w.uid.split(':')[0] == f):
                goal_at[f] = e.t
        for w in e.units.values():
            kind = w.option['kind'] if w.option else 'IDLE'
            for i, m in enumerate(w.members):
                time[m][('root' if i == 0 else 'aboard', kind)] += e.dt
            f = w.uid.split(':')[0]
            if kind in ('WAIT', 'IDLE') and f not in done_at:
                idle_work[w.members[0]] += e.dt

    env.look_hook, env.tick_hook = on_look, on_tick;k = 0
    while not env.done and k < 6000:
        for uid in env.decision_units():
            env.act(uid, choose(env, uid, env.candidates(uid)));k += 1
        env.advance()
    disc = {m: collections.Counter() for m in mods}
    for (f, what, o), (t, m) in first.items():
        disc[m][what] += 1
    return dict(layout=lay['seed'], seed=seed, success=env.success, t=env.t, done_at=done_at, goal_at=goal_at,
                named_at={f: {str(q): t for q, t in v.items()} for f, v in named_frac.items()},
                modules={m: dict(look=dict(look[m]), time={f'{r}/{a}': v for (r, a), v in time[m].items()}, idle_work=idle_work[m],
                                 found=dict(disc[m])) for m in mods})


def summary(rows, label=''):
    ok = [r for r in rows if r['success']];print(f'== {label}: success {len(ok)}/{len(rows)}, mean time {np.mean([r["t"] for r in ok]):.0f} s')
    for L in ('H', 'C', 'A'):
        M = [r['modules'][m] for r in ok for m in r['modules'] if m.endswith(':' + L)];T = [r['t'] for r in ok for m in r['modules'] if m.endswith(':' + L)]
        root = np.mean([sum(v for k, v in x['time'].items() if k.startswith('root/')) / t for x, t in zip(M, T)])
        expl = [sum(x['time'].get(f'root/{a}', 0.) for a in WORK) for x in M]
        idle = np.mean([sum(x['time'].get(f'root/{a}', 0.) for a in ('WAIT', 'IDLE')) / t for x, t in zip(M, T)])
        c = collections.Counter()
        for x in M:
            c.update(x['look'])
        eff = sum(x['look'].get('new_set', 0) for x in M) / max(1., sum(expl))
        fd = collections.Counter()
        for x in M:
            fd.update(x.get('found', {}))
        print(f'  {L}: root {100 * root:3.0f}% | explore+inspect {np.mean(expl):4.0f} s ({eff:.2f} new cells/s) | first to detect '
              f'{fd["detect"] / len(M):4.1f}, to name {fd["name"] / len(M):4.1f} objects | looks {c["looks"] / len(M):4.1f}: seen before by '
              f'another module {c["redundant"] / max(1, c["cells"]):.2f}, by itself {c["repeat"] / max(1, c["cells"]):.2f} | idle while not all '
              f'found {np.mean([x["idle_work"] for x in M]):3.0f} s, idle overall {100 * idle:2.0f}%')
    sets = [(r, f) for r in ok for f in r['named_at']]
    med = lambda v: float(np.median(v)) if len(v) else float('nan')
    print(f'  per set (median): objects named 50 % at {med([r["named_at"][f]["0.5"] for r, f in sets if "0.5" in r["named_at"][f]]):.0f} s, '
          f'90 % at {med([r["named_at"][f]["0.9"] for r, f in sets if "0.9" in r["named_at"][f]]):.0f} s, all at '
          f'{med([r["named_at"][f]["1.0"] for r, f in sets if "1.0" in r["named_at"][f]]):.0f} s; goal known at '
          f'{med([r["goal_at"][f] for r, f in sets if f in r["goal_at"]]):.0f} s; everything (all + goal) at {med([r["done_at"][f] for r, f in sets if f in r["done_at"]]):.0f} s')


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('--policy', required=True);ap.add_argument('--greedy', action='store_true')
    ap.add_argument('--radio', type=float, default=1.);ap.add_argument('--horizon', type=float, default=3600.)
    ap.add_argument('--tiers', default='nominal');ap.add_argument('--start');ap.add_argument('--procs', type=int, default=14)
    ap.add_argument('--plans', action='store_true');ap.add_argument('--reconfig', default='primitive')
    ap.add_argument('--layouts', default=str(HERE / 'layouts/dev_b10_6to7.5.json'));ap.add_argument('--out')
    a = ap.parse_args();state = None;name = a.policy
    if a.policy.endswith('.pt'):
        import torch
        state = torch.load(a.policy, map_location='cpu');name = 'greedy' if a.greedy else 'sample'
    lays = load_layouts(a.layouts)
    with Pool(a.procs) as pool:
        rows = pool.map(episode, [(name, state, l, s, a.radio, a.horizon, a.tiers, a.start, a.plans, a.reconfig) for l in lays for s in (1000, 1001)])
    if a.out:
        json.dump(rows, open(a.out, 'w'))
    summary(rows, a.policy)
