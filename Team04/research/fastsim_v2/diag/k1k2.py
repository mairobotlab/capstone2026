"""Premise tests K1 and K2 (research log 8.57, pre-registered 11-03), on the regret map's grid and keys.
K1 fixed teams: each set's composition chosen at the start and kept (Planned.fixed: no regroup by the task layer);
the first d sets docked, the next s as H-A + C, the next x apart (H + C + A); d = 0 only without tier 3.
K2 tuned adaptive rule: the first d0 sets docked; a docked set splits when it knows no tier 3 on the floor and the share
of floor it has not seen is >= theta; a split set re-docks when it knows >= m tier 3 on the floor and no tier 1/2;
tuned on train layouts (24 per size, seed 0), selected by the smallest worst-cell gap to the best tuned setting.
Usage: diag/k1k2.py k1|k2tune|k2eval [procs] ; diag/k1k2.py report"""
import ast
import json
import os
import sys
from multiprocessing import Pool

import numpy as np

sys.path.insert(0, '.')
import features as F  # v2 P8 (11-23, V2_LOG_KO.md 15): k2_rule reads what a unit type can carry
import head_train
import planned
from sim import load_layouts

INF = float('inf')
DEV = [('layouts/dev_w1set_6to9.json', (INF,)), ('layouts/dev_w2set_9to12.json', (1., 2., 3., INF)),
       ('layouts/dev_w3set_11to14.json', (1., 2., 3., INF))]
TRAIN = [('layouts/train_w1set_6to9.json', (INF,)), ('layouts/train_w2set_9to12.json', (1., 2., 3., INF)),
         ('layouts/train_w3set_11to14.json', (1., 2., 3., INF))]
MIXES = ('no3', 'nominal', 'heavy')
OUT = {'k1': 'results/k1_dev.json', 'k2tune': 'results/k2_tune_train.json', 'k2eval': 'results/k2_dev.json'}
SEL = 'results/k2_selected.json'
if os.environ.get('K1K2_TAG'):                          # (11-05 re-tune with the fixed code: its own files)
    OUT = {k: v.replace('.json', f"_{os.environ['K1K2_TAG']}.json") for k, v in OUT.items()};SEL = SEL.replace('.json', f"_{os.environ['K1K2_TAG']}.json")


def fixed_team(forms):
    """K1: set i wants forms[i] from the start and keeps it (always answered; Planned keeps `now` when the answer is
    not reachable, and a docked set asked with staying no option stays docked, as P0)."""
    return lambda env, uid, now, options: forms[int(uid.split(':')[0][1:]) - 1]


def k2_rule(d0, theta, m):
    """K2 on what the asking unit knows (as the rules and the head).
    v2 P8 (11-23, V2_LOG_KO.md 15): in the system's composition vocabulary (planned.ladder: docked D, split S), so it runs
    on s-bot too. 'tier 3' = a known floor object no unit of S can carry, 'tier 1/2' = one a unit of S can carry
    (features._can on the description). MASCOT: D = 'HCA', S = 'HA+C' (H-A carries tiers 1 and 2, C nothing): the same
    counts and answers as before (checked mission by mission against results/v2/k2_tune_1set.json)."""
    def ch(env, uid, now, options):
        D, S, _ = planned.ladder(env);split_types = planned.comps(env)[S]
        k = env.units[uid].know
        floor = [r['cls'] for o, r in k.objs.items() if isinstance(o, int) and r['state'] == 'floor' and r['cls'] is not None]
        small = sum(any(F._can(env, ty, c) for ty in split_types) for c in floor);t3 = len(floor) - small
        if env.t == 0.:
            want = D if int(uid.split(':')[0][1:]) <= d0 else S
            return want if want in options else now
        if now == D and theta is not None and t3 == 0 and S in options:
            free = ~k.occ                                   # (its own map; 11-05 information fix)
            if float((free & ~k.looked & ~k.dead).sum()) / max(1., float(free.sum())) >= theta:
                return S
        if now == S and t3 >= m and small == 0 and D in options:
            return D
        return now if now in options else (S if S in options else options[0])
    return ch


def compositions(N, mix):
    """(d, s, x) with d + s + x = N that can carry every box of the mix; (N, 0, 0) is P0 (in the regret map)."""
    out = []
    for d in range(N + 1):
        for s_ in range(N - d + 1):
            x = N - d - s_
            if (d, s_, x) != (N, 0, 0) and (d >= 1 or (mix == 'no3' and s_ >= 1)):
                out.append((d, s_, x))
    return out


def k2_grid(N):
    return [(d0, th, m) for d0 in range(N + 1) for th in (None, .5, .2) for m in (1, 2) if not (d0 == N and th is None and m == 2)]


def one(a):
    f, li, s, r, mix, kind, par = a
    lay = load_layouts(f)[li];sets = len({u.split(':')[0] for u in lay['robots']})
    seed = 1000 + s if os.environ.get('K1K2_SEEDS') == 'old' else head_train.env_seed(lay, s)    # (11-05: each world its own draws)
    env = head_train.make_env(lay, seed, r, .5 if mix == 'heavy' else None, 'nominal' if mix == 'heavy' else mix)
    if kind == 'k1':
        d, s_, x = par
        p = planned.Planned(fixed_team(['HCA'] * d + ['HA+C'] * s_ + ['H+C+A'] * x))
        p.fixed = True
    else:
        p = planned.Planned(k2_rule(*par))
    t = head_train.play(env, p)
    return dict(sets=sets, li=li, s=s, r=r, mix=mix, arm=f'{kind}:{par}', ok=env.success, t=t)


def jobs(mode):
    J = []
    if mode == 'k1':
        for f, radios in DEV:
            N = len({u.split(':')[0] for u in load_layouts(f)[0]['robots']})
            for li in range(48):
                for s in (0, 1):
                    for r in radios:
                        for mix in MIXES:
                            J += [(f, li, s, r, mix, 'k1', c) for c in compositions(N, mix)]
                            if li < 8 and s == 0:                      # reproduction: (N, 0, 0) must equal P0
                                J.append((f, li, s, r, mix, 'k1', (N, 0, 0)))
    elif mode == 'k2tune':
        for f, radios in TRAIN:
            N = len({u.split(':')[0] for u in load_layouts(f)[0]['robots']})
            J += [(f, li, 0, r, mix, 'k2', g) for li in range(24) for r in radios for mix in MIXES for g in k2_grid(N)]
    else:
        sel = {int(k): tuple(v) for k, v in json.load(open(SEL)).items()}
        for f, radios in DEV:
            N = len({u.split(':')[0] for u in load_layouts(f)[0]['robots']})
            J += [(f, li, s, r, mix, 'k2', sel[N]) for li in range(48) for s in (0, 1) for r in radios for mix in MIXES]
    return J


def select(R):
    """Per team size: the tuned setting with the smallest worst-cell gap to the best setting in that cell."""
    sel = {}
    for N in (1, 2, 3):
        by = {}
        for x in R:
            if x['sets'] == N:
                by.setdefault((x['mix'], x['r']), {}).setdefault(x['arm'], []).append(x['t'])
        cells = sorted(by)
        arms = sorted(by[cells[0]])
        mean = {(c, a): np.mean(by[c][a]) for c in cells for a in arms}
        gap = {a: max(mean[(c, a)] - min(mean[(c, b)] for b in arms) for c in cells) for a in arms}
        best = min(arms, key=lambda a: (gap[a], np.mean([mean[(c, a)] for c in cells])))
        sel[N] = ast.literal_eval(best.split(':', 1)[1])
        print(f'{N} set(s): selected {best} worst-cell gap {gap[best]:.0f} s; next: ' +
              ', '.join(f'{a} {gap[a]:.0f}' for a in sorted(arms, key=gap.get)[1:4]))
    json.dump({str(k): v for k, v in sel.items()}, open(SEL, 'w'))


def report():
    RM = json.load(open('results/regret_map_dev.json'))
    key = lambda x: (x['sets'], x['li'], x['s'], x['r'], x['mix'])
    M, P0 = {}, {}
    for x in RM:
        M.setdefault((x['sets'], x['mix'], x['r'], x['arm']), []).append(x['t'])
        if x['arm'] == 'P0':
            P0[key(x)] = x['t']
    rules = ('P0', 'S1', 'MIX', 'MIX2', 'B0', 'D3', 'SDF')
    cells = sorted({(x['sets'], x['mix'], x['r']) for x in RM})
    best_rule = {c: min(np.mean(M[(*c, a)]) for a in rules) for c in cells}
    learned = {}
    for x in RM:
        if x['arm'] == 'learned':
            learned[key(x)] = x['t']
    if os.path.exists(OUT['k1']):
        K1 = json.load(open(OUT['k1']))
        rep = [x for x in K1 if x['arm'] == f"k1:{(x['sets'], 0, 0)}"]
        print(f"K1 reproduction of P0: {sum(P0[key(x)] == x['t'] for x in rep)}/{len(rep)} identical")
        T = {}
        for x in K1:
            if x['arm'] != f"k1:{(x['sets'], 0, 0)}":
                T.setdefault(x['arm'], {}).setdefault((x['sets'], x['mix'], x['r']), {})[key(x)] = x['t']
        for c in cells:                                         # P0 = (N, 0, 0)
            T.setdefault(f"k1:{(c[0], 0, 0)}", {})[c] = {key(x): x['t'] for x in RM if x['arm'] == 'P0' and (x['sets'], x['mix'], x['r']) == c}
        unsafe = {a: max(np.mean(list(d.values())) / np.mean([learned[k] for k in d]) - 1 for d in v.values()) for a, v in T.items()}
        print('K1-a (each fixed team, worst cell: % slower than learned):')
        for a, u in sorted(unsafe.items(), key=lambda z: z[1]):
            print(f'   {a:18s} {100 * u:+6.1f} %  {"OK (>= 10 %)" if u >= .10 else "SAFE?"}')
        ok_b = 0
        for c in cells:
            arms = [a for a in T if c in T[a]]
            bf = min(arms, key=lambda a: np.mean(list(T[a][c].values())))
            ks = sorted(T[bf][c]);d = np.array([learned[k] - T[bf][c][k] for k in ks])
            lo, hi = d.mean() - 1.96 * d.std(ddof=1) / np.sqrt(len(d)), d.mean() + 1.96 * d.std(ddof=1) / np.sqrt(len(d))
            good = d.mean() <= 0 or lo <= 0 <= hi;ok_b += good
            print(f'   {c[0]} set {c[1]:7s} radio {c[2]:>4}: best fixed {bf:16s} learned - it {d.mean():+6.0f} s [{lo:+.0f}, {hi:+.0f}] {"ok" if good else "WORSE"}')
        print(f'K1-b: learned not slower than the best fixed team in {ok_b}/{len(cells)} cells (pass >= 25)')
    if os.path.exists(OUT['k2eval']):
        K2 = json.load(open(OUT['k2eval']))
        by = {}
        for x in K2:
            by.setdefault((x['sets'], x['mix'], x['r']), []).append(x['t'])
        for N in (1, 2, 3):
            cs = [c for c in cells if c[0] == N]
            r2 = [np.mean(by[c]) - best_rule[c] for c in cs];rl = [np.mean(M[(*c, 'learned')]) - best_rule[c] for c in cs]
            print(f'K2 {N} set(s): tuned rule worst {max(r2):+.0f} mean {np.mean(r2):+.0f} | learned worst {max(rl):+.0f} mean {np.mean(rl):+.0f}'
                  f' | failures {sum(1 for x in K2 if x["sets"] == N and not x["ok"])}')


if __name__ == '__main__':
    mode = sys.argv[1]
    if mode == 'report':
        report();sys.exit()
    procs = int(sys.argv[2]) if len(sys.argv) > 2 else 6
    J = jobs(mode);R = []
    print(mode, len(J), 'missions', flush=True)
    with Pool(procs, maxtasksperchild=40) as p:
        for i, x in enumerate(p.imap_unordered(one, J, chunksize=4), 1):
            R.append(x)
            if i % 500 == 0:
                print(f'{i}/{len(J)}', flush=True)
    json.dump(R, open(OUT[mode], 'w'))
    if mode == 'k2tune':
        select(R)
    print('done', mode, flush=True)
