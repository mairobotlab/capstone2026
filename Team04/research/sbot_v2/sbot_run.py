"""Run a module of the frozen fast-simulator code on system B without changing it: before the module's main() runs,
head_train.make_env becomes B's environment model, planned.Planned B's rule model, and B's rules join the rule registry
(explore_train.RULES). The learning modules call these through their modules, and forked pool workers inherit them.
Run from research/fastsim_v2 (the modules' relative paths):
  python -B ../sbot_v2/sbot_run.py head_train --run ../../sbot_v2/runs/NAME ...   (its own arguments)
  python -B ../sbot_v2/sbot_run.py explore_rpi collect ... | alloc_rpi collect ... | explore_rpi fit ...
Prints the hash of every frozen module the run imported and of B's files: a run records exactly which code it used."""
import hashlib
import importlib
import json
import sys
from pathlib import Path

import sbot_env
import sbot_planned
import sbot_rules

import explore_train  # noqa: E402  (on the path through sbot_env)
import head_train  # noqa: E402
import planned  # noqa: E402

head_train.make_env = sbot_env.make_env
planned.Planned = sbot_planned.SPlanned
explore_train.RULES.update(sbot_rules.RULES)


def hashes():
    """sha1 (12 hex) of every imported module of the frozen directory and of B's directory, and of B's description."""
    out = {}
    for m in list(sys.modules.values()):
        f = Path(getattr(m, '__file__', None) or '/')
        if f.suffix == '.py' and f.parent in (sbot_env.FAST, sbot_env.HERE, sbot_env.FAST / 'diag'):
            out[str(f.relative_to(f.parents[1]))] = hashlib.sha1(f.read_bytes()).hexdigest()[:12]
    s = sbot_env.HERE / 'systems/sbot.json';out[str(s.relative_to(s.parents[2]))] = hashlib.sha1(s.read_bytes()).hexdigest()[:12]
    return dict(sorted(out.items()))


if __name__ == '__main__':
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    mod = importlib.import_module(sys.argv[1]);sys.argv = [f'{sys.argv[1]}.py'] + sys.argv[2:]
    print('sbot_run code', json.dumps(hashes()), flush=True)
    mod.main()
