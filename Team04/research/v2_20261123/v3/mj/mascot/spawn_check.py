"""v3 MJ: the MuJoCo world builder and spawner with three sets (9 robots): each world of the given files through
trials.sets_world_v2 (regenerated, checked to be its layout) -> mascot_sim.build_world (the sim_bridge's model) -> 2 s of
physics standing still; per world the robots spawned (as sim_bridge takes them: mascot_base.robot.ROBOTS present), the
sets and namespaces plan_sets makes (trials.sets_of), the tag materials, the largest drift and whether every train
stays docked (neighbours at DOCK_PITCH within 3 mm). mascot conda env, ROS sourced:
  python -B research/v2_20261123/v3/mj/mascot/spawn_check.py FILE.json [FILE.json ...]"""
import math
import os
import sys
from pathlib import Path

import mujoco
import numpy as np

REPO = Path(__file__).resolve().parents[5]
os.environ.setdefault('MASCOT_FASTSIM', str(REPO / 'research/fastsim_v2'))
sys.path.insert(0, str(REPO / 'software/simulation/source'))
import mascot_sim as S  # noqa: E402
from mascot_base.robot import DOCK_PITCH, ROBOTS, TAG_IDS  # noqa: E402
from mascot_mission.trials import sets_of, sets_world_v2  # noqa: E402

bad = 0
for f in sys.argv[1:]:
    import json
    os.environ['MASCOT_LAYOUTS'] = str(Path(f).resolve())
    for lay in json.loads(Path(f).read_text())['layouts']:
        w = sets_world_v2(lay['seed'])
        m, d, spawn = S.build_world(w)
        robots = [r for r in ROBOTS if r in spawn]
        sets, ns = sets_of(list(w['robots']))
        tags = sorted(m.mat(i).name for i in range(m.nmat) if m.mat(i).name.startswith('tag'))
        pos = lambda r: d.body(r.upper()).xpos[:2].copy()
        p0 = {r: pos(r) for r in robots}
        for _ in range(int(2.0 / m.opt.timestep)):
            mujoco.mj_step(m, d)
        drift = max(float(np.linalg.norm(pos(r) - p0[r])) for r in robots)
        gaps = [abs(math.dist(pos(a), pos(b)) - DOCK_PITCH) for s in sets for a, b in zip(s, s[1:])]
        ok = (len(robots) == 3 * len(lay['units']) == 3 * len(sets) and set(robots) == set(w['robots'])
              and tags == sorted(f'tag{TAG_IDS[r]}' for r in robots if r in TAG_IDS) and drift < 0.01 and max(gaps) < 0.003
              and np.isfinite(d.qpos).all())
        bad += not ok
        print(f"{lay['seed']}: {'ok' if ok else 'FAIL'} {len(robots)} robots {robots}, namespaces {ns}, tags {tags}, "
              f"{len(w['boxes'])} boxes, nbody {m.nbody}, ncon {d.ncon}, drift {drift * 1000:.1f} mm, dock gaps max {max(gaps) * 1000:.2f} mm")
print(f'spawn check: {"PASS" if not bad else f"FAIL {bad}"}')
sys.exit(1 if bad else 0)
