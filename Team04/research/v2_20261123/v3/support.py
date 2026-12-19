"""v3 (V3_DESIGN_KO.md 1.7, user 11-27 "data-range limit"): the learned allocation's carry answer (D1: deliver now / look
on, asked every 60 s while carrying) is used only within the range of the time carried that its training records
cover; beyond it the allocator answers None, which planned.Planned._carry reads as the rule's answer (deliver once past
rules.CARRY_S). The bound is the largest "time carried / CARRY_S" in the replicate's allocation records (the last input
of every option row: alloc_rpi.carry_row; 0 in plan rows) -- read from the data, no value to tune.
Why (V2_LOG 31): v2's replicate r2 failed 19 test missions by carrying the last box 1033-4026 s while looking again
until the time limit; its records reach 3.07 (368 s). Deployment only: training, its records and the fits are as they
are. Used by test_v3.py (fast simulator) and to be used the same way by the MuJoCo bridge.
Check: python -B ../v2_20261123/v3/support.py   (from research/fastsim_v2, venv-learn)"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, '.')                              # (research/fastsim_v2)
import alloc_rpi  # noqa: E402
import rules  # noqa: E402


def bound(records):
    """The largest time carried / CARRY_S in an allocation record file (results/v3/train/a_r<r>.npz)."""
    z = np.load(records, allow_pickle=True)
    return float(max(c[:, -1].max() for c in z['C']))


class CarrySupport:
    """The learned allocator with its carry answers limited to its records' range (plan answers unchanged)."""
    def __init__(self, alloc, bound_):
        self.alloc, self.bound, self.beyond = alloc, bound_, 0

    def __getattr__(self, k):
        if k in ('alloc', 'bound', 'beyond') or k.startswith('__'):
            raise AttributeError(k)
        return getattr(self.alloc, k)

    def __call__(self, env, uid, opts):
        if alloc_rpi.is_carry(opts):
            u = env.units[uid]
            if u.t_load is not None and (env.t - u.t_load) / rules.CARRY_S > self.bound:
                self.beyond += 1
                return None
        return self.alloc(env, uid, opts)


def records_of(alloc_spec):
    """The record file of a learned arm's allocation fits: runs/v3_alloc_r<r>_f<f>/alloc.pt -> results/v3/train/a_r<r>.npz
    (MASCOT) or ../sbot_v2/results/v3/train/a_r<r>.npz (s-bot)."""
    p = Path(alloc_spec.split(',')[0]);r = p.parent.name.split('_')[2][1:]
    root = Path('../sbot_v2') if 'sbot_v2' in str(p) else Path('.')
    return root / f'results/v3/train/a_r{r}.npz'


if __name__ == '__main__':
    class U:
        t_load = 0.

    class E:
        t = 0.;units = {'u': U()}

    seen = []
    cs = CarrySupport(lambda env, uid, opts: seen.append(1) or 'learned', 1.5)
    carry = [None, dict(kind='CARRY', go=True)]
    E.t = 179.;assert cs(E, 'u', carry) == 'learned'                  # 179 / 120 = 1.49 <= 1.5: the learned answer
    E.t = 181.;assert cs(E, 'u', carry) is None and cs.beyond == 1     # 1.51 > 1.5: the rule's answer
    assert cs(E, 'u', [None, dict(kind='PLAN'), dict(kind='PLAN')]) == 'learned'     # a plan decision: unchanged
    U.t_load = None;assert cs(E, 'u', carry) == 'learned'
    assert records_of('runs/v3_alloc_r2_f0/alloc.pt,runs/v3_alloc_r2_f1/alloc.pt') == Path('results/v3/train/a_r2.npz')
    assert records_of('../sbot_v2/runs/v3_alloc_r1_f0/alloc.pt') == Path('../sbot_v2/results/v3/train/a_r1.npz')
    for r in range(3):
        print(f'v2 records r{r}: bound {bound(f"results/v2/train/a_r{r}.npz"):.3f} (x 120 s)')
    print('support selftest: pass')
