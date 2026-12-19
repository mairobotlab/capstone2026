"""Same-abstraction planner (the paper's 'does learning help beyond planning on the same model' baseline): at each of
B0's composition decisions, every option is played to the end k times in the fast simulator itself and the one with
the least mean time is taken (a rollout algorithm: one-step lookahead over a base chooser, Bertsekas; with the base
B0's own rule it does no worse than B0 where the model is right). The rollouts are paired (common random numbers per
sample, the same for every option).

Fair use of information: the hidden state is resampled per sample from what the deciding unit knows -- the class of
every box it has not named (not seen, or seen by lidar only) is drawn from B0's prior (tiers uniform 1..3,
compose.P_TIER), whatever the world's tiers are; camera shade is redrawn. NOT resampled (an advantage the planner has
over B0 and the head, stated with every result): where the unseen boxes and an unseen tower are. If this planner does
not beat the learned head, a fully fair one would not either; if it does, that part must be removed before a claim.

RolloutChooser(base, k, salt): a planned.Planned chooser; set .planned to the Planned it serves (its wants)."""
import copy
import math

import numpy as np

import planned
from sim import _seg


def resample(env, uid, rng):
    """A copy of env with the classes of the boxes no unit of uid's set has named drawn anew (uniform 1..3) and their
    shade redrawn."""
    e = copy.deepcopy(env);fam = uid.split(':')[0]
    named = {o for u in e.units.values() if u.uid.startswith(fam + ':') for o, r in u.know.objs.items() if r['cls'] is not None}
    fp = e.sys.s.get('footprints', {});sen = e.sys.s['sensing']
    for i, ob in enumerate(e.objects):                # (named by any unit of the set: its class is known, kept)
        if ob['state'] == 'floor' and i not in named:
            ob['cls'] = int(rng.integers(1, 4))
            ob['shade'] = float(rng.uniform(-math.pi, math.pi)) if rng.random() < sen['p_shade'] else None
            b = e.L['boxes'][i]
            e._masks[i] = e.grid.mask([_seg(ob['xy'], b.get('yaw', 0.), fp.get('upright_m', .05) if b.get('upright', True)
                                            else e.sys.s['object_classes'][str(ob['cls'])].get('length_m', .2))])
    e._update_map()
    return e


def play(env, pol, k_max=20000):
    n = 0
    while not env.done and n < k_max:
        for u in env.decision_units():
            env.act(u, pol.choose(env, u, env.candidates(u)));n += 1
        env.advance()
    return env.t if env.success else env.H + 600.


class RolloutChooser:
    def __init__(self, base, k=4, salt=0, tie_s=1.):
        self.base, self.k, self.salt, self.tie = base, k, salt, tie_s
        self.planned = None;self.calls = 0;self.log = []

    def __call__(self, env, uid, now, options):
        fam = uid.split(':')[0];self.calls += 1
        cand = list(options)
        rng = np.random.default_rng((self.salt, self.calls))
        T = {f: [] for f in cand}
        for j in range(self.k):
            e0 = resample(env, uid, np.random.default_rng((self.salt, self.calls, j)))
            for f in cand:
                e = copy.deepcopy(e0);e.crn = (self.salt, self.calls, j);e.crn_n = {}
                p = planned.Planned(self.base)
                p.force(e, uid, f, planned.events(e, uid))     # (11-05: the set's want lives in the unit's knowledge)
                e.act(uid, p.choose(e, uid, e.candidates(uid)))
                T[f].append(play(e, p))
        m = {f: float(np.mean(v)) for f, v in T.items()}
        best = min(m, key=m.get)
        pick = now if now in m and m[now] - m[best] < self.tie else best
        self.log.append(dict(t=round(env.t), now=now, options=cand, means={f: round(v, 1) for f, v in m.items()}, pick=pick))
        del rng
        return pick


def chooser(base='B0', k=4, salt=0):
    """A Planned with the rollout chooser over `base` ('B0' B0's own rule, 'S1' split-once)."""
    b = {'B0': planned.b0_rule, 'S1': planned.split_once}[base]
    rc = RolloutChooser(b, k, salt);pol = planned.Planned(rc);rc.planned = pol
    return pol, rc
