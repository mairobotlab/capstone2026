"""Decision audit: are a team policy's decisions, and their timing, the best it could have made?

At decision states sampled from the policy's own episodes (dev layouts), the deciding unit's choice and alternatives
are forced: the best candidate of every other kind, and 'later' (WAIT, the same decision 10 s on). Each is followed by
K rollouts of the same policy to the end (on-policy Q). Regret = mean mission time after the choice minus the best
alternative's; 'significantly better' = Welch p < 0.05. Reported by the chosen kind and by module letter of the
deciding root (H, C, A), and how often acting now beat waiting (timing). Works for rules and learned checkpoints.
Usage: decision_audit.py --policy P2|<ckpt.pt> [--tiers nominal] [--layouts 24] [--k 4] [--p 0.05] [--out f.json]
"""
import argparse
import collections
import copy
import json
import random
from multiprocessing import Pool

import numpy as np
from scipy import stats

from sim import Env, System, load_layouts, HERE

SPEC = json.loads((HERE / 'systems/mascot.json').read_text())


class Policy:
    """A rule object or a learned actor (greedy), copyable for rollouts (the actor is stateless and shared)."""
    def __init__(self, name, state=None, mode='greedy', seed=0, switch_s=None):
        """mode 'greedy' (argmax; the head reconfigures only when it saves > switch_s seconds) or 'sample' (the
        policy's own distribution without the exploration floor, seeded: paired evaluations)."""
        self.name = name;self.rule = None;self.actor = None;self.mode = mode;self.rng = np.random.default_rng(seed)
        if name in ('P0', 'P1', 'P2', 'P3', 'P4', 'D3p', 'SCp'):
            from rules import D3Plus, Docked, ScatterGather, ScatterPlus, SplitD3, SplitPursuit
            self.rule = dict(P0=Docked, P1=SplitPursuit, P2=SplitD3, P3=lambda: ScatterGather('HA+C'), P4=lambda: ScatterGather('HCA'), D3p=D3Plus, SCp=ScatterPlus)[name]()
        else:
            from policy import TeamPolicy
            self.actor = TeamPolicy(state)        # (a checkpoint dict, or an old bare actor state)
            if switch_s is not None:              # (an explicit study only; the deployment margin is the checkpoint's)
                self.actor.switch_s = switch_s

    def __deepcopy__(self, memo):
        p = copy.copy(self);p.rule = copy.deepcopy(self.rule, memo);p.rng = np.random.default_rng(int(self.rng.integers(1 << 31)))
        if self.actor is not None:                # the learned policy's networks are shared, its watchdog state is not
            p.actor = copy.copy(self.actor);p.actor.last = dict(self.actor.last)
        return p

    def choose(self, env, uid, cs):
        if self.rule is not None:
            return self.rule.choose(env, uid, cs)
        return self.actor.choose(env, uid, cs, self.mode, self.rng, eps=0.)


def alternatives(cs, chosen):
    first = {}
    for c in sorted(cs, key=lambda c: c.get('dist', 0.)):
        first.setdefault(c['kind'], c)
    alts = [chosen] + [c for k, c in first.items() if k != chosen['kind'] and k not in ('ACCEPT', 'REJECT')]
    if chosen['kind'] != 'WAIT' and 'WAIT' in first and first['WAIT'] not in alts:
        alts.append(first['WAIT'])
    return alts[:6]


def light(env):
    for g in env.grid._graphs.values():
        g['cache'] = {}
    return env


def rollout(env, pol, uid, c, seed):
    e = copy.deepcopy(env);p = copy.deepcopy(pol);e.rng = np.random.default_rng(seed);e.act(uid, c);k = 0
    while not e.done and k < 6000:
        for v in e.decision_units():
            e.act(v, p.choose(e, v, e.candidates(v)));k += 1
        e.advance()
    return e.t if e.success else e.H + 600.


def episode(a):
    name, state, lay, seed, K, prob, tiers, radio = a[:8];reconfig = a[8] if len(a) > 8 else 'primitive';plans = a[9] if len(a) > 9 else False
    from ppo import TIERS
    pol = Policy(name, state);env = Env(System(SPEC), lay, seed=seed, horizon=3600., comm_range=radio, tier_override=TIERS[tiers], reconfig=reconfig,
                                       share_plans=plans)
    rnd = random.Random(seed * 7 + 3);out = [];k = 0
    while not env.done and k < 6000:
        for uid in env.decision_units():
            cs = env.candidates(uid);c = pol.choose(env, uid, cs);k += 1
            if cs[0]['kind'] not in ('ACCEPT', 'REJECT') and rnd.random() < prob:
                alts = alternatives(cs, c)
                if len(alts) >= 2:
                    light(env)
                    rows = [dict(kind=x['kind'], T=[rollout(env, pol, uid, x, 10_000 * seed + 97 * j + 13 * i) for j in range(K)])
                            for i, x in enumerate(alts)]
                    out.append(dict(layout=lay['seed'], seed=seed, t=env.t, ut=env.units[uid].ut, root=uid.split(':')[1],
                                    chosen=c['kind'], alts=rows))
            env.act(uid, c)
        env.advance()
    return out


def report(states):
    by = collections.defaultdict(lambda: collections.Counter());reg = collections.defaultdict(list)
    for s in states:
        A = s['alts'];me = A[0];mt = np.mean(me['T'])
        best = min(A[1:], key=lambda x: np.mean(x['T']))
        r = mt - np.mean(best['T']);sig = np.std(me['T']) + np.std(best['T']) > 0 and r > 0 and \
            stats.ttest_ind(me['T'], best['T'], equal_var=False).pvalue < .05
        for key in (('kind', s['chosen']), ('module', s['root']), ('all', '')):
            by[key]['n'] += 1;by[key]['worse'] += sig;reg[key].append(max(0., r))
        w = next((x for x in A[1:] if x['kind'] == 'WAIT'), None)
        if w is not None:
            d = np.mean(w['T']) - mt;key = ('timing', s['chosen'])
            by[key]['n'] += 1;by[key]['wait_better'] += d < 0 and stats.ttest_ind(me['T'], w['T'], equal_var=False).pvalue < .05
            reg[key].append(d)
    for key in sorted(by, key=lambda k: (k[0], -by[k]['n'])):
        c = by[key]
        if key[0] == 'timing':
            print(f'  timing {key[1]:11s} n={c["n"]:3d}: waiting 10 s first changes the mission by {np.mean(reg[key]):+6.1f} s on average, '
                  f'significantly better in {c["wait_better"]}/{c["n"]}')
        else:
            print(f'  {key[0]:6s} {key[1]:11s} n={c["n"]:3d}: an alternative significantly better in {c["worse"]:3d} '
                  f'({100 * c["worse"] / c["n"]:3.0f}%), mean regret {np.mean(reg[key]):5.1f} s')


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('--policy', required=True);ap.add_argument('--tiers', default='nominal')
    ap.add_argument('--layouts', type=int, default=24);ap.add_argument('--k', type=int, default=4);ap.add_argument('--p', type=float, default=.05)
    ap.add_argument('--radio', type=float, default=1.);ap.add_argument('--out');ap.add_argument('--procs', type=int, default=14)
    ap.add_argument('--reconfig', default='primitive');ap.add_argument('--plans', action='store_true')
    a = ap.parse_args();state = None;name = a.policy
    if a.policy.endswith('.pt'):
        import torch
        state = torch.load(a.policy, map_location='cpu');name = 'learned'
    lays = load_layouts(HERE / 'layouts/dev_b10_6to7.5.json')[:a.layouts]
    with Pool(a.procs) as pool:
        states = [s for r in pool.map(episode, [(name, state, l, 3000 + i, a.k, a.p, a.tiers, a.radio, a.reconfig, a.plans) for i, l in enumerate(lays)]) for s in r]
    if a.out:
        json.dump(states, open(a.out, 'w'))
    print(f'== {a.policy} [{a.tiers}]: {len(states)} decision states')
    report(states)
