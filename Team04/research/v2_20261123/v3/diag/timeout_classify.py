"""V2_LOG 31: every learned-arm 'horizon' failure of the v2 MASCOT test re-run (v2 models, frozen code, test worlds of v2,
which the v2 test already opened) and classified: 'carried to the end' (an object still aboard at the time limit, every
other object delivered) or other. Output v3/diag/timeout_classify.jsonl. Run from research/fastsim_v2 with venv-learn
and the usual settings: python -B ../v2_20261123/v3/diag/timeout_classify.py [--procs 2]"""
import json
import sys
from multiprocessing import Pool

sys.path.insert(0, '.');sys.path.insert(0, 'diag');sys.path.insert(0, '../v2_20261123/checks')
import head_train  # noqa: E402
import joint_rpi as J  # noqa: E402
import k2v2  # noqa: E402
import test_v2 as T  # noqa: E402


def one(x):
    lay = T.layouts(x['sets'], 'test')[x['li']];mk, Pol, H = k2v2.system('mascot')
    env = mk(lay, head_train.env_seed(lay, x['s']), x['r'], horizon=H)
    b = J.base(*T.learned_spec('mascot', x['arm']), x['sets'])
    t = head_train.play(env, Pol(b['chooser'], b['explorer'], None, b['allocator']))
    st = [o['state'] for o in env.objects]
    aboard = [(o['cls'], o['holder'], round(env.t - env.units[o['holder']].t_load) if env.units.get(o['holder']) and env.units[o['holder']].t_load is not None else None)
              for o in env.objects if o['state'] == 'aboard']
    kind = 'carried to the end' if aboard and all(s in ('delivered', 'aboard') for s in st) else 'other'
    return dict(arm=x['arm'], sets=x['sets'], li=x['li'], s=x['s'], r=x['r'], same=(t == x['t']), kind=kind, states=st, aboard=aboard)


if __name__ == '__main__':
    procs = int(sys.argv[sys.argv.index('--procs') + 1]) if '--procs' in sys.argv else 2
    R = [json.loads(l) for l in open('results/v2/test_map_mascot.jsonl')]
    F = [x for x in R if x['arm'][0] in 'LG' and x['arm'] not in ('L', 'G') and not x['ok'] and x['why'] == 'horizon']
    k2v2.system('mascot')
    with Pool(procs) as p, open('../v2_20261123/v3/diag/timeout_classify.jsonl', 'w') as f:
        for y in p.imap_unordered(one, F):
            f.write(json.dumps(y) + '\n');f.flush()
    import collections
    Y = [json.loads(l) for l in open('../v2_20261123/v3/diag/timeout_classify.jsonl')]
    print(len(Y), 'horizon failures re-run; reproduced', sum(y['same'] for y in Y))
    print(collections.Counter((y['arm'], y['kind']) for y in Y))
