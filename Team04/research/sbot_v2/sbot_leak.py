"""The frozen information-leak regression test (diag/leak_test.py, research log 8.63) on system B, before its training
(S3, research log 8.81): at every third decision of five missions, every decision input of the deciding unit is computed
again on a copy of the world where what the unit does not know is changed; any difference is a leak. The missions are
B's (one and two sets; the frozen list has three-set worlds); the test itself is the frozen one. --fresh: the copy also
drops the environment's caches (B's view cache; the approach cache, which the frozen copy keeps from the true world).
--deep (implies --fresh): the copy also moves every object the unit knows on the floor within twice its record's error
and makes every second of them gone in truth (taken by someone the unit has not heard of).
Run from research/fastsim_v2:  python -B ../sbot_v2/sbot_leak.py [--fresh | --deep] [--inject NAME]"""
import sys

import sbot_run  # noqa: F401  (B's environment, rule model and rules in place of MASCOT's)

sys.path.insert(0, str(sbot_run.sbot_env.FAST / 'diag'))
import leak_test as L  # noqa: E402

INF = float('inf')
L.MISSIONS = [('layouts/v2_dev_2set.json', 0, 1.), ('layouts/v2_dev_2set.json', 3, 1.), ('layouts/v2_dev_2set.json', 1, 2.),
              ('layouts/v2_dev_2set.json', 2, 3.), ('layouts/v2_dev_1set.json', 0, INF)]     # (v2 P7: v2 dev worlds)
if '--fresh' in sys.argv or '--deep' in sys.argv:
    _a = L.scramble_a

    def _fresh(env, uid, rng):
        e = _a(env, uid, rng);e._appr = {};e.__dict__.pop('_vc', None)
        if '--deep' in sys.argv:
            k = e.units[uid].know;sig = 2 * e.sys.s['sensing']['record_sigma_m']
            for n, o in enumerate(sorted(b for b, r in k.objs.items() if isinstance(b, int) and r['state'] == 'floor')):
                ob = e.objects[o]
                if ob['state'] != 'floor':
                    continue
                ob['xy'] = (ob['xy'][0] + float(rng.uniform(-sig, sig)), ob['xy'][1] + float(rng.uniform(-sig, sig)))
                if n % 2:
                    ob['state'] = 'delivered'
            e.grid.set_dynamic(e._floor_mask())
        return e
    L.scramble_a = _fresh

if __name__ == '__main__':
    print('sbot_leak code', sbot_run.json.dumps(sbot_run.hashes()), flush=True)
    sys.exit(L.main())
