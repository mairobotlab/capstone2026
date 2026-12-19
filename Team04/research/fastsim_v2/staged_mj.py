"""The staged model of the final test (research log 8.66: the composition ensemble learned first, then exploration and
skill use on records under it; replicates r = 0, 1, 2) as numpy plug-ins -- what runs in the MuJoCo mission node and on
the robots' Pis, where there is no torch (research log 8.68). The heads read the frozen feature code (compose,
explore_head, alloc_rpi) unchanged; only their forward passes are numpy.
  python -B staged_mj.py export R    -> runs/staged/staged_rR.npz: the three heads' weights + meta (sources, sha256)
  python -B staged_mj.py check R     G1a: numpy vs torch q and choice on the recorded decisions (results/r2/x_rR.npz,
                                      a_rR.npz, j_rR_comp.npz); with torch it saves the torch q's, without it (the
                                      mission node's python) it compares against those
  python -B staged_mj.py replay      G1b: 12 dev missions with the numpy plug-ins vs results/r2/dev_map.json
In code: plugins(npz) -> dict(chooser, explorer, allocator), as joint_rpi.base builds the test's learned_r arm."""
import hashlib
import json
import os
import sys
import types
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
try:
    import torch  # (export and the torch side of check only)
except ImportError:              # explore_head and alloc_rpi import torch for training only: a stand-in lets them import
    torch = types.ModuleType('torch');torch.nn = types.ModuleType('torch.nn');torch.nn.Module = object
    torch.Tensor = type('Tensor', (), {})        # (scipy's array-API checks read torch.Tensor once a 'torch' is imported)
    sys.modules.update({'torch': torch, 'torch.nn': torch.nn})
import alloc_rpi as A  # noqa: E402
import compose  # noqa: E402
import explore_head as X  # noqa: E402
import planned  # noqa: E402
from policy import _NpMLP  # noqa: E402

TORCH = hasattr(torch, 'from_numpy')
CK = 'runs/r2_comp_s{r}/head_60.pt', 'runs/r2_explore_r{r}_f{f}/explore.pt', 'runs/r2_alloc_r{r}_f{f}/alloc.pt'
OUT = HERE / 'runs/staged'
SETTINGS = dict(FASTSIM_SENSE='b0', FASTSIM_RING_FIX='1', FASTSIM_COMMIT='0')   # as the heads were trained and tested


def _x(s, c):
    return np.concatenate([np.broadcast_to(s, (len(c), len(s))), c], -1).astype(np.float32)


class NpEns:
    """compose.EnsHead: per member the MLP minus the reconfiguration prior (temperature units); an option's q over
    staying = the smallest over the members."""
    def __init__(self, members, temp, cd):
        self.m, self.temp, self.cd = [_NpMLP(w, 'q.') for w in members], temp, cd

    def __call__(self, s, c, b=0):                       # (b: the anchor, as compose.EnsHead.forward)
        x = _x(s, c);q = np.stack([f(x)[:, 0] for f in self.m]) - c[:, 1] * 120. / self.temp
        return (q - q[:, b:b + 1]).min(0)


class NpMean:
    """explore_head.Mean of ExHeads: the mean q (seconds) of the fits."""
    def __init__(self, fits, cd):
        self.f, self.cd = [_NpMLP(w, 'q.') for w in fits], cd

    def __call__(self, s, c):
        x = _x(s, c)
        return np.mean([f(x)[:, 0] for f in self.f], 0)


class NpExplorer(X.Explorer):
    def q(self, env, uid, cands):
        S, C = self.feats(env, uid, cands)
        return self.head(S, C), S, C


class NpAllocator(A.Allocator):
    """alloc_rpi.Allocator with the numpy forward pass."""
    def _q(self, S, C):
        return self.head(S, C)


def export(r):
    arr, src = {}, {}
    files = [('comp', CK[0].format(r=r))] + [(f'{k}/f{f}', p.format(r=r, f=f)) for k, p in (('explore', CK[1]), ('alloc', CK[2])) for f in range(3)]
    for key, p in files:
        d = torch.load(HERE / p, map_location='cpu', weights_only=False)
        arr.update({f'{key}/{k}': v.numpy() for k, v in (d['struct'] if key == 'comp' else d['explore']).items()})
        src[p] = hashlib.sha256((HERE / p).read_bytes()).hexdigest()
        if key == 'comp':
            meta = dict(replicate=r, temp=float(d['s_temp']), members=len({k.split('.')[1] for k in d['struct']}),
                        trained=dict(sense=d['sense'], ring=d['ring'], commit=d['commit'], code=d['code']))
    meta.update(sources=src, fits=3, cd=dict(comp=arr['comp/members.0.q.0.weight'].shape[1] - compose.SD,
                                            explore=arr['explore/f0/q.0.weight'].shape[1] - X.SD, alloc=arr['alloc/f0/q.0.weight'].shape[1] - X.SD),
                how='chooser planned.HeadChooser(min over members, greedy, tie 1 s); explorer X.Explorer(mean of fits, greedy, '
                    'tie 0); allocator alloc_rpi.Allocator(mean of fits, margin 0) -- as joint_rpi.base')
    assert meta['cd']['comp'] == compose.CD and meta['trained'] == dict(sense='b0', ring='1', commit='0', code=meta['trained']['code'])
    OUT.mkdir(exist_ok=True);out = OUT / f'staged_r{r}.npz'
    np.savez(out, meta=np.array(json.dumps(meta)), **arr)
    print(out, len(arr), 'arrays', json.dumps(meta)[:300])


def load(path):
    z = np.load(path, allow_pickle=False);meta = json.loads(str(z['meta']))
    w = lambda pre: {k[len(pre):]: z[k] for k in z.files if k.startswith(pre)}
    return (NpEns([w(f'comp/members.{i}.') for i in range(meta['members'])], meta['temp'], meta['cd']['comp']),
            NpMean([w(f'explore/f{f}/') for f in range(meta['fits'])], meta['cd']['explore']),
            NpMean([w(f'alloc/f{f}/') for f in range(meta['fits'])], meta['cd']['alloc']), meta)


def plugins(path):
    """The learned_r arm of the final test with numpy heads: the same classes and settings as joint_rpi.base."""
    comp, ex, al, _ = load(path)
    return dict(chooser=planned.HeadChooser(comp, mode='greedy'),
                explorer=NpExplorer(ex, 'greedy', tie_s=0., feats={X.TD: X.task_feats, X.TD2: X.task_feats2}.get(ex.cd, X.feats)),
                allocator=NpAllocator(al, 0.))


PICK = dict(comp=lambda q: compose.pick(q, 'greedy', None, 30., .1, 1., stay_prior=30.),          # HeadChooser
            explore=lambda q: compose.pick(q / 30., 'greedy', None, 30., .1, 0., stay_prior=0.),   # Explorer, tie 0
            alloc=lambda q: 0 if int(np.argmax(q)) == 0 or q.max() - q[0] <= 0. else int(np.argmax(q)))   # Allocator
TOL = dict(comp=1e-5, explore=1e-3, alloc=1e-3)   # (comp in temperature units, the others in seconds)


def check(r):
    comp, ex, al, meta = load(OUT / f'staged_r{r}.npz');ref = OUT / f'torchq_r{r}.npz'
    recs = dict(comp=f'results/r2/j_r{r}_comp.npz', explore=f'results/r2/x_r{r}.npz', alloc=f'results/r2/a_r{r}.npz')
    heads = dict(comp=comp, explore=ex, alloc=al);tq, ok = {}, True
    if TORCH:
        import explore_rpi as E
        import joint_rpi as J
        th = dict(comp=J.load_comp(CK[0].format(r=r)), explore=E.load(','.join(CK[1].format(r=r, f=f) for f in range(3))),
                  alloc=E.load(','.join(CK[2].format(r=r, f=f) for f in range(3))))
    else:
        saved = np.load(ref, allow_pickle=True)
    for k, f in recs.items():
        z = np.load(HERE / f, allow_pickle=True);cd = heads[k].cd
        cs = [np.asarray(c, np.float32)[:, :cd] for c in z['C']]
        if TORCH:
            with torch.no_grad():
                tq[k] = [th[k](torch.from_numpy(s)[None], torch.from_numpy(c)[None])[0].numpy() for s, c in zip(z['S'], cs)]
        else:
            tq[k] = list(saved[k])
        nq = [heads[k](s, c) for s, c in zip(z['S'], cs)]
        dq = max(float(np.abs(a - b).max()) for a, b in zip(tq[k], nq))
        same = sum(PICK[k](a) == PICK[k](b) for a, b in zip(tq[k], nq));dev = sum(PICK[k](a) != 0 for a in tq[k])
        good = dq <= TOL[k] and same == len(nq);ok &= good
        print(f'G1a r{r} {k:8s} {len(nq):5d} decisions: max |dq| {dq:.2e} (tol {TOL[k]:.0e}), same choice {same}/{len(nq)}, '
              f'torch deviates from option 0 in {dev}  {"PASS" if good else "FAIL"}')
    if TORCH:
        ragged = {}
        for k, v in tq.items():
            ragged[k] = np.empty(len(v), object)
            for i, x in enumerate(v):
                ragged[k][i] = x
        np.savez(ref, **ragged)
    print(f'G1a r{r}: {"PASS" if ok else "FAIL"} ({"torch" if TORCH else "no torch: saved torch q"}, numpy {np.__version__}, python {sys.version.split()[0]})')
    return ok


def _mission(a):
    li, r, rep = a
    import head_train
    from sim import load_layouts
    lay = load_layouts(str(HERE / 'layouts/dev_w2set_9to12.json'))[li];b = plugins(OUT / f'staged_r{rep}.npz')
    env = head_train.make_env(lay, head_train.env_seed(lay, 0), r, None, 'nominal')
    t = head_train.play(env, planned.Planned(b['chooser'], b['explorer'], None, b['allocator']))
    return li, r, rep, t, env.success, b['explorer'].n, b['allocator'].n


def replay():
    """G1b: dev 2-set worlds 0-5 x radio inf and 2 m, nominal, env seed 0, replicate = world mod 3, vs the dev map."""
    assert all(os.environ.get(k) == v for k, v in SETTINGS.items()), f'set {SETTINGS}'
    ref = {(x['li'], x['r'], x['arm']): x['t'] for x in json.load(open(HERE / 'results/r2/dev_map.json'))
           if x['sets'] == 2 and x['s'] == 0 and x['mix'] == 'nominal' and x['arm'].startswith('learned_')}
    from multiprocessing import Pool
    with Pool(3) as p:
        res = p.map(_mission, [(li, r, li % 3) for li in range(6) for r in (float('inf'), 2.)])
    same = 0
    for li, r, rep, t, ok, xn, an in res:
        t0 = ref[(li, r, f'learned_{rep}')];same += t == t0
        print(f'G1b world {li} radio {r} replicate {rep}: {t:.1f} s (dev map {t0:.1f}) {"same" if t == t0 else "DIFFERENT"}; '
              f'success {ok}; explorer {xn[1]}/{xn[0]} and allocator {an[1]}/{an[0]} deviations')
    print(f'G1b: {same}/{len(res)} identical  {"PASS" if same == len(res) else "FAIL"}')


if __name__ == '__main__':
    cmd = sys.argv[1] if len(sys.argv) > 1 else ''
    if cmd == 'export':
        export(int(sys.argv[2]))
    elif cmd == 'check':
        sys.exit(0 if check(int(sys.argv[2])) else 1)
    elif cmd == 'replay':
        replay()
    else:
        sys.exit(__doc__)
