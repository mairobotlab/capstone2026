"""Worlds of the MuJoCo evaluation's distribution (trials.mission_world: one docked MASCOT, MASCOT_BOXES boxes of
random tiers, the tower MASCOT_TOWER_CLEAR from walls, every box loadable by the docked train -- the user's rules of
2026-10-15/16), as fast-simulator layouts (worlds.from_world) and, with --worlds-dir, as the world JSONs the MuJoCo
trials load. Seeds must not touch worlds5 (10-29, the final test) or worlds5cal (101-120).
Usage: mjworlds.py --seeds 40000:42000 --out layouts/train_mj5.json [--worlds-dir DIR] [--procs 6]"""
import argparse
import json
import os
import sys
from multiprocessing import Pool
from pathlib import Path

import worlds

RESERVED = set(range(10, 30)) | set(range(101, 121))


def one(seed):
    worlds._setup()
    import types                                          # (the ROS package mascot_sim is shadowed by simulation/source's
    sys.modules.setdefault('mascot_sim.trials', types.SimpleNamespace(_sim_dir=lambda: worlds.REPO / 'software/simulation'))
    from mascot_mission.trials import mission_world      #  mascot_sim.py module here: give mission_world its _sim_dir)
    try:
        w = mission_world(seed)
    except RuntimeError as e:                             # (worldgen found no room, e.g. for the tower 1 m clear: the
        return seed, None, str(e)                         #  world is rejected and recorded, as worlds.py rejects)
    return seed, w, worlds.from_world(w, seed=seed)


def main():
    p = argparse.ArgumentParser();p.add_argument('--seeds', required=True);p.add_argument('--out', type=Path, required=True)
    p.add_argument('--worlds-dir', type=Path);p.add_argument('--procs', type=int, default=6)
    a = p.parse_args();lo, hi = (int(x) for x in a.seeds.split(':'));seeds = list(range(lo, hi))
    assert not RESERVED & set(seeds), 'reserved seeds (worlds5 / worlds5cal)'
    os.environ.setdefault('MASCOT_BOXES', '5');os.environ.setdefault('MASCOT_TOWER_CLEAR', '1.0')
    with Pool(a.procs) as pool:
        rows = pool.map(one, seeds, chunksize=4)
    bad = [(s, why) for s, w, why in rows if w is None];rows = [r for r in rows if r[1] is not None]
    if a.worlds_dir:
        a.worlds_dir.mkdir(parents=True, exist_ok=True)
        for s, w, _ in rows:
            (a.worlds_dir / f'{s}.json').write_text(json.dumps(w))
    a.out.write_text(json.dumps(dict(split=a.seeds, boxes=int(os.environ['MASCOT_BOXES']), size=None,
                                     generator=f"trials.mission_world MASCOT_BOXES={os.environ['MASCOT_BOXES']} MASCOT_TOWER_CLEAR={os.environ['MASCOT_TOWER_CLEAR']}",
                                     layouts=[l for _, _, l in rows], rejected=bad), separators=(',', ':')))
    print(f'{len(rows)} layouts ({len(bad)} rejected) -> {a.out}' + (f', worlds -> {a.worlds_dir}' if a.worlds_dir else ''))


if __name__ == '__main__':
    sys.exit(main())
