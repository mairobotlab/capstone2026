"""v3 MJ: the 3-set MuJoCo worlds with the generator of v2mj_1set / v2mj_2set (research/fastsim_v2/p9/worlds_v2.py gen:
worlds.py's v2 generator, seeds 700000 + 10000 x sets + i), in this process (worlds_v2's pool replaced by map: one python),
then split as P9B split the 1- and 2-set files (V2_LOG_KO.md 22.3): i = 0-5 the analysis worlds p9/worlds/v2mj_3set.json,
i >= 6 the smoke worlds p9/worlds/v2smoke_3set.json. Run from research/fastsim_v2 with venv-learn (as p9b/gen_worlds.sh):
  python -B ../v2_20261123/v3/mj/mascot/gen_worlds3.py [N]      (N worlds, default 7: 730000-730006)
Regeneration check afterwards in the mascot conda env: python -B p9/worlds_v2.py verify p9/worlds/v2{mj,smoke}_3set.json"""
import json
import sys
from pathlib import Path

sys.path.insert(0, 'p9')
import worlds_v2 as W  # noqa: E402


class _Map:                                           # (worlds_v2.gen's Pool, in this process)
    def __init__(self, n):
        pass

    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False

    def map(self, f, xs, chunksize=1):
        return list(map(f, xs))


W.Pool = _Map
n = int(sys.argv[1]) if len(sys.argv) > 1 else 7
full = Path('p9/worlds/v2mj_3set_all.json')
W.gen(3, n, 1, str(full))
d = json.loads(full.read_text())
assert not d['rejected'] and [L['seed'] for L in d['layouts']] == [730000 + i for i in range(n)], (d['rejected'], [L['seed'] for L in d['layouts']])
for name, part, split in (('v2mj_3set.json', d['layouts'][:6], d['split']), ('v2smoke_3set.json', d['layouts'][6:], d['split'] + '_smoke(i>=6)')):
    Path('p9/worlds', name).write_text(json.dumps(dict(d, split=split, layouts=part), separators=(',', ':')))
    print(name, [L['seed'] for L in part])
full.unlink()
