"""Round 2 (research/round2/ROUND2_PLAN.md): one more policy-improvement step for the composition head.

What this module adds, without changing a frozen file (as research/sbot_v2/sbot_run.py does, the learner's functions are
replaced in memory before its main() runs; forked pool workers inherit them):
  pi1(r, sets)          replicate r's v3 policy exactly as the v3 test deployed it (test_v3.v3_spec + guarded_base:
                        composition head greedy, exploration and allocation fits, the carry-support guard).
  continuation(...)     what plays an option on to the end of the mission in a rollout:
                          'hold'    v3's labels: the base policy hold, B0's exploration and allocation (head_train.rollout)
                          'hold_x'  hold for the composition, pi_1's exploration and allocation (audit)
                          'keep_x'  the set keeps the composition it has (hold's answer only when staying is not
                                    offered), pi_1's exploration and allocation: a persistent role (audit, arm P)
                          'pi1'     pi_1 whole (the policy-iteration step)
  episode(a)            head_train.episode with two changes: the training missions run pi_1's exploration and
                        allocation (PLUGINS; the deployed state distribution), and every option is played on by CONT.
Run from research/fastsim_v2 with R2_SYSTEM=mascot|sbot (default mascot) and the v3 environment variables
(FASTSIM_SENSE=b0 for MASCOT, sbot for s-bot; FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES="")."""
import copy
import functools
import math
import os
import sys
from pathlib import Path

import numpy as np

RES = Path(__file__).resolve().parents[1]
for _p in (RES / 'v2_20261123/v3', RES / 'v2_20261123/checks', RES / 'fastsim_v2/diag', RES / 'fastsim_v2'):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))
SYSTEM = os.environ.get('R2_SYSTEM', 'mascot')
assert SYSTEM in ('mascot', 'sbot'), SYSTEM
if SYSTEM == 'sbot':
    sys.path.insert(0, str(RES / 'sbot_v2'))
    import sbot_run  # noqa: E402,F401  (s-bot's environment model, rule model and rules in place of MASCOT's)

import head_train  # noqa: E402
import planned  # noqa: E402
import test_v3 as V  # noqa: E402

CONTS = ('hold', 'hold_x', 'keep_x', 'pi1')
REP, CONT, PLUGINS = 0, 'pi1', True          # set by r2_train.py before head_train.main() (inherited by the workers)
# Experiment D's damped deployments of pi_1's composition chooser, fixed before any run (ROUND2_PLAN.md 4.2):
# (margin s, anchor, cooldown s); the comments give the short names used in the plan. V0 is pi_1 as deployed in v3.
VARIANTS = {'V0': (1., 'hold', 0.),        # ref      as tested
            'V1': (60., 'hold', 0.),       # tie60    a higher threshold; ties go to the base policy (which re-docks)
            'V2': (1., 'stay', 0.),        # stay1    ties go to staying
            'V3': (30., 'stay', 0.),       # stay30
            'V4': (120., 'stay', 0.),      # stay120
            'V5': (1., 'hold', 120.),      # hold120  no change for 120 s after the set's last change
            'V6': (1., 'hold', 300.)}      # hold300


class Damped(planned.HeadChooser):
    """pi_1's composition chooser (greedy) with a margin (tie_s), an anchor ('hold': the base policy's answer, as v3;
    'stay': the composition the set has now) and a cooldown (after one of its own changes the set keeps its composition
    while staying is offered). Damped(head, *VARIANTS['V0']) answers as v3's chooser. One per mission (it keeps times)."""
    def __init__(self, head, margin, anchor, cooldown):
        super().__init__(head, mode='greedy', tie_s=margin, anchor='hold' if anchor == 'hold' else None)
        self.cooldown, self.last, self.changes = cooldown, {}, 0

    def __call__(self, env, uid, now, options):
        fam = uid.split(':')[0]
        if self.cooldown > 0. and now in options and env.t - self.last.get(fam, -math.inf) < self.cooldown:
            return now
        ans = super().__call__(env, uid, now, options)
        if ans != now:
            self.last[fam] = env.t;self.changes += 1
        return ans


def keep(env, uid, now, options):
    """The persistent composition chooser ('keep_x'): the set keeps what it has; when staying is not offered (B0's
    procedures: a regroup), the base policy hold answers."""
    return now if now in options else planned.hold(env, uid, now, options)


def sets_of(lay):
    return len({m.split(':')[0] for m in lay['robots']})


@functools.lru_cache(maxsize=None)
def pi1(r, sets):
    """Replicate r's v3 policy as deployed in the v3 test: {'chooser', 'explorer', 'allocator'} (stateless but for
    counters, so one per process and team size is reused)."""
    return V.guarded_base(*V.v3_spec(SYSTEM, f'L{r}'), sets)


def continuation(cont, r, sets, pol=None):
    """The rule model that plays an option on. 'hold' is head_train.rollout's (nothing carried over from the mission);
    'hold_x' and 'pi1' start with the mission's allocation plans and look-on answers, as joint_rpi.rollout does.
    'pi1:Vk' (experiment B-s): pi_1 with its composition chooser damped as experiment D's variant Vk (a fresh Damped per
    rollout: a cooldown running at the branch point is not carried into the rollout)."""
    if cont == 'hold':
        return planned.Planned(planned.hold)
    b = pi1(r, sets)
    ch = (planned.hold if cont == 'hold_x' else keep if cont == 'keep_x' else
          Damped(b['chooser'].head, *VARIANTS[cont[4:]]) if cont.startswith('pi1:')
          else b['chooser'])
    p = planned.Planned(ch, b['explorer'], None, b['allocator'])
    if pol is not None:
        p.plans = {k_: dict(v, boxes=list(v['boxes'])) for k_, v in pol.plans.items()}
        p.carry_dec = dict(pol.carry_dec)
    return p


def rollout(env, uid, form, ev, salt, cont, r, sets, pol=None):
    """head_train.rollout with the continuation as a parameter: from a copy of the state at a decision of uid, the set
    wants `form` (no new ask at these events), then the mission to its end (common random numbers: salt)."""
    e = copy.deepcopy(env);e.crn = salt;e.crn_n = {}
    p = continuation(cont, r, sets, pol)
    p.force(e, uid, form, ev)
    e.act(uid, p.choose(e, uid, e.candidates(uid)))
    return head_train.play(e, p)


def episode(a):
    """head_train.episode (same arguments, two passes, branching, labels, result) with the mission's exploration and
    allocation pi_1's when PLUGINS, and the options played on by CONT. PLUGINS False and CONT 'hold' is head_train.episode
    (r2_selftest.py checks it bit for bit)."""
    state, lay, seed, radio, p3, branch, k, temp, eps, prior, clip, *bn = a
    head = head_train._head(state);s0 = head_train.SIM[0];sets = sets_of(lay)
    b = pi1(REP, sets) if PLUGINS else dict(explorer=None, allocator=None)

    def run(at):
        rng = np.random.default_rng(seed + 7);recs = [];dec = [];box = []
        env = head_train.make_env(lay, seed, radio, p3)

        def rec(env_, uid, now, names, S, C):
            dec.append((env_.t, now, names))
            if len(dec) - 1 in at:
                ev = planned.events(env_, uid)
                T = {f: np.mean([rollout(env_, uid, f, ev, seed * 101 + len(recs) * 13 + s, CONT, REP, sets, box[0])
                                 for s in range(k)]) for f in names}
                gaps = np.clip(np.array([T[names[0]] - T[f] for f in names]), -clip, clip)
                recs.append((S, C, gaps, env_.t == 0., names))
        pol = planned.Planned(planned.HeadChooser(head, temp, 'sample', rng, eps, prior, rec=rec), b['explorer'], None, b['allocator'])
        box.append(pol)
        return env, head_train.play(env, pol), recs, dec
    env, t, recs, dec = run(set())
    at = head_train.at_uniform(len(dec), branch, seed)
    if at:
        env, t, recs, dec2 = run(at)
        same = dec2 == dec
    else:
        same = True
    return dict(t=t, ok=env.success, recs=recs, dec=dec, same=same, sim_s=head_train.SIM[0] - s0,
                split0=any(x[2] == 'DECOUPLED' and x[0] <= 30. for x in env.log),
                switches=sum(1 for x in env.log if x[2] in ('DECOUPLED',)) // 2)
