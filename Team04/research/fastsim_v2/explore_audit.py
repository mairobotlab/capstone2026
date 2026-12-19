"""Exploration audit: where does redundant looking come from, and could the looker have known? For a team policy on
dev layouts, every camera look is split into cells new to the team, repeats of the module's own looks, and cells a
teammate had already seen -- the last divided into KNOWN-redundant (the looker's own map already held them: a decision
cost) and UNKNOWN-redundant (never received: an information cost that only contact could have removed). Looks are
also attributed to the option in progress (EXPLORE, INSPECT, ACQUIRE, ...). EXPLORE decisions are audited for
proximity to a teammate the chooser knew about (its last position or shared plan) when another block of similar size
lay farther away. Usage: explore_audit.py --policy <ckpt.pt|P0|D3p|P4|SCp> --radio 3 --tiers no3 [--layouts 24]"""
import argparse
import collections
import json
import math
from multiprocessing import Pool

import numpy as np

from decision_audit import Policy
from ppo import TIERS
from sim import Env, System, load_layouts, HERE

SPEC = json.loads((HERE / 'systems/mascot.json').read_text())


def episode(a):
    name, state, lay, seed, radio, tiers = a
    pol = Policy('learned', state) if state is not None else Policy(name)
    env = Env(System(SPEC), lay, seed=seed, horizon=3600., comm_range=radio, tier_override=TIERS[tiers], share_plans=True,
              reconfig='form' if state is not None else 'primitive')      # (rules use the primitive couplings)
    free = env.free_cells;mods = sorted(lay['robots']);fams = sorted({m.split(':')[0] for m in mods})
    set_seen = {f: np.zeros_like(free) for f in fams};mod_seen = {m: np.zeros_like(free) for m in mods}
    look = collections.Counter();by_opt = collections.Counter();ex = collections.Counter()

    def on_look(u, sl, view):
        m = u.members[0];f = m.split(':')[0];v = view & free[sl];S = set_seen[f][sl];M = mod_seen[m][sl];K = u.know.looked[sl]
        opt = u.option['kind'] if u.option else 'IDLE'
        c = dict(cells=int(v.sum()), new_team=int((v & ~S).sum()), repeat=int((v & M).sum()),
                 red_known=int((v & S & ~M & K).sum()), red_unknown=int((v & S & ~M & ~K).sum()))
        look.update(c)
        for k_, v_ in c.items():
            by_opt[(opt, k_)] += v_
        S |= v;M |= v
    env.look_hook = on_look
    k = 0
    while not env.done and k < 6000:
        for uid in env.decision_units():
            cs = env.candidates(uid);c = pol.choose(env, uid, cs);k += 1
            if c['kind'] == 'EXPLORE':
                u = env.units[uid];fam = uid.split(':')[0];near = []
                for mm, (x, y, t) in u.know.last.items():          # teammates the chooser knows about (own set, not aboard)
                    if mm.split(':')[0] != fam or mm in u.members:
                        continue
                    pl = u.know.plan.get(mm)
                    if pl is not None and pl[3] >= t:
                        x, y = pl[0], pl[1]
                    near.append((x, y))
                d_t = min((math.dist(c['target'], p) for p in near), default=math.inf)
                alts = [o for o in cs if o['kind'] == 'EXPLORE' and o is not c and o['cells'] >= .7 * c['cells']]
                d_alt = max((min((math.dist(o['target'], p) for p in near), default=math.inf) for o in alts), default=-math.inf)
                ex['decisions'] += 1
                if d_t < 1.5:
                    ex['near_teammate'] += 1
                    if d_alt > d_t + 1.:
                        ex['near_with_farther_alt'] += 1
            env.act(uid, c)
        env.advance()
    return dict(ok=env.success, t=env.t, look=dict(look), by_opt={f'{o}|{k_}': v for (o, k_), v in by_opt.items()}, ex=dict(ex))


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('--policy', required=True);ap.add_argument('--radio', type=float, default=3.)
    ap.add_argument('--tiers', default='no3');ap.add_argument('--layouts', type=int, default=24);ap.add_argument('--procs', type=int, default=12)
    a = ap.parse_args();state = None
    if a.policy.endswith('.pt'):
        import torch
        state = torch.load(a.policy, map_location='cpu')
    lays = load_layouts(HERE / 'layouts/dev_b10_6to7.5.json')[:a.layouts]
    with Pool(a.procs) as pool:
        R = pool.map(episode, [(a.policy, state, l, s, a.radio, a.tiers) for l in lays for s in (1000, 1001)])
    L = collections.Counter();B = collections.Counter();E = collections.Counter()
    for r in R:
        L.update(r['look']);B.update(r['by_opt']);E.update(r['ex'])
    n = len(R);c = max(1, L['cells'])
    print(f'== {a.policy} radio {a.radio:g} m {a.tiers}: ok {sum(r["ok"] for r in R)}/{n}, mean t {np.mean([r["t"] for r in R if r["ok"]]):.0f} s')
    print(f'  looked cells/ep {L["cells"] / n:.0f}: new to team {100 * L["new_team"] / c:.0f}%, own repeat {100 * L["repeat"] / c:.0f}%, '
          f'teammate-seen & KNOWN to looker {100 * L["red_known"] / c:.0f}%, teammate-seen & UNKNOWN to looker {100 * L["red_unknown"] / c:.0f}%')
    for opt in ('EXPLORE', 'INSPECT', 'ACQUIRE', 'DELIVER', 'RENDEZVOUS', 'RALLY'):
        tot = B.get(f'{opt}|cells', 0)
        if tot:
            print(f'    during {opt:10s}: {tot / n:5.0f} cells/ep, new {100 * B[f"{opt}|new_team"] / tot:3.0f}%, known-redundant {100 * B[f"{opt}|red_known"] / tot:3.0f}%, unknown-redundant {100 * B[f"{opt}|red_unknown"] / tot:3.0f}%')
    if E['decisions']:
        print(f'  EXPLORE decisions/ep {E["decisions"] / n:.1f}: target within 1.5 m of a known teammate position/plan {100 * E["near_teammate"] / E["decisions"]:.0f}%, '
              f'of which a similar block lay >1 m farther from the teammate {100 * E["near_with_farther_alt"] / max(1, E["decisions"]):.0f}%')
