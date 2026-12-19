"""v3 diagnosis (V2_LOG 31): why did v2's learned replicate r2 (L2) time out in 10 of its two-set radio-1 m test missions
while its composition-only arm (G2, same head) failed once? Re-runs one such v2 test mission (v2 models, frozen code)
and prints where the time went: the event log's last entries, boxes left (known / unknown), each unit's last activity.
Run from research/fastsim_v2 with venv-learn and the usual settings: python -B ../v2_20261123/v3/diag/l2_timeout.py ARM LI S R"""
import collections
import sys

sys.path.insert(0, '.');sys.path.insert(0, 'diag');sys.path.insert(0, '../v2_20261123/checks')
import head_train  # noqa: E402
import joint_rpi as J  # noqa: E402
import k2v2  # noqa: E402
import test_v2 as T  # noqa: E402

arm, li, s, r = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), float(sys.argv[4])
sets = 2
lay = T.layouts(sets, 'test')[li];mk, Pol, H = k2v2.system('mascot')
env = mk(lay, head_train.env_seed(lay, s), r, horizon=H)
b = J.base(*T.learned_spec('mascot', arm), sets)
calls = collections.Counter()


def wrap(name, f):
    def g(*a, **k):
        calls[name] += 1
        return f(*a, **k)
    return g


xs = []


def explorer(env_, uid, cands):
    c = b['explorer'](env_, uid, cands);calls['explore'] += 1
    xs.append((round(env_.t), uid, len(cands), next(i for i, x in enumerate(cands) if x is c), round(env_.seen_share(uid), 3),
               {k: (round(v, 2) if isinstance(v, float) else v) for k, v in c.items() if k in ('target', 'xy', 'pos', 'kind', 'gain', 'new', 'frontier')}))
    return c


pol = Pol(b['chooser'], explorer if b['explorer'] else None, None, wrap('alloc', b['allocator']) if b['allocator'] else None)
t = head_train.play(env, pol)
print(f'{arm} test 2 sets world {li} seed {s} radio {r:g}: ok {env.success} t {t} env.t {env.t} stuck {getattr(env, "stuck", None)}')
print('decision calls', dict(calls))
log = getattr(env, 'log', [])
print('events', len(log));kinds = collections.Counter(str(e[1]) if isinstance(e, (list, tuple)) and len(e) > 1 else str(e)[:30] for e in log)
print('event kinds (top)', kinds.most_common(15))
print('explore calls (t, uid, n cands, chosen index, seen share, chosen):')
for x in xs[::max(1, len(xs) // 40)]:
    print('  ', x)
if xs:
    print('first candidate keys', sorted(b.get('_k', [])))
print('objects at the end:')
for o in env.objects:
    d = o if isinstance(o, dict) else vars(o)
    print('  ', {k: (round(v, 2) if isinstance(v, float) else v) for k, v in d.items() if not callable(v) and k not in ('approaches',)})
for uid, u in env.units.items():
    k = u.know
    print('  unit', uid, 'form', getattr(u, 'form', None) or getattr(u, 'ut', None), 'xy', (round(u.x, 2), round(u.y, 2)), 'cargo', getattr(u, 'cargo', None),
          'known objs', None if k is None else {o: r.get('state') for o, r in k.objs.items()})
