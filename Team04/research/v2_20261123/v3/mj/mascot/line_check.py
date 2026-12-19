"""v3 MJ: the bridge's tower lines (bridge_v2.OwnMirror._lines) are always lines the fast simulator's ring table knows:
the case of the 2-set smoke 720006 (another set's boxes laid within 10 deg of one another, four of them: one line
'2-1-1-1' laid by a 2-train -> ring.halfangle KeyError) and longer ones, before the fix (snapshots/
bridge_v2_before_line_fix_1129.py: must fail) and now (must pass). mascot conda env, ROS sourced:
  python -B research/v2_20261123/v3/mj/mascot/line_check.py"""
import importlib.util
import json
import sys
from pathlib import Path
from types import SimpleNamespace

M = Path(__file__).resolve().parent
FAST = M.parents[3] / 'fastsim_v2'
sys.path[:0] = [str(FAST), str(FAST / 'p9')]
import ring  # noqa: E402


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path);mod = importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
    return mod


lay = json.loads((FAST / 'p9/worlds/v2smoke_2set.json').read_text())['layouts'][0]
env = SimpleNamespace(L={'delivery_radius': float(lay['delivery_radius'])})


def lines(B, tiers, members):
    team = SimpleNamespace(world=SimpleNamespace(log=[]), link=SimpleNamespace(contact={'/m2': {'units': [{'members': m} for m in members]}}))
    kb = SimpleNamespace(objects=[dict(id=i, kind='box', state='laid', tier=t, xy=(1.0 + 0.3 * i, 0.02 * (-1) ** i)) for i, t in enumerate(tiers)])
    return B.OwnMirror(lay, head='head')._lines(team, kb, dict(xy=(0.0, 0.0)))


def known(ls):
    try:
        for b, tiers, n, kind in ls:
            for back in (2, 3):
                ring.halfangle(tiers, back, n, env, kind)
        return True
    except KeyError as e:
        return repr(e)


cases = [((2, 1, 1, 1), [['head2', 'abdomen2'], ['chest2']]), ((1, 2, 3, 1, 1, 2, 2), [['head2', 'chest2', 'abdomen2']]),
         ((1, 1), [['head2', 'abdomen2']]), ((3,), [['head2'], ['chest2'], ['abdomen2']])]
old = load(M / 'snapshots/bridge_v2_before_line_fix_1129.py', 'bridge_old');new = load(FAST / 'p9/bridge_v2.py', 'bridge_new')
ok = True
for tiers, members in cases:
    o, n = lines(old, tiers, members), lines(new, tiers, members)
    print(tiers, 'before:', [x[1:] for x in o], known(o), '| now:', [x[1:] for x in n], known(n))
    ok &= known(n) is True and (o == n if len(tiers) <= 3 else known(o) is not True)   # (up to 3: as before; longer: failed before)
print('line check:', 'PASS' if ok else 'FAIL')
sys.exit(0 if ok else 1)
