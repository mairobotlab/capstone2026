"""Trials of the docked train moving as one body (mascot_skills.train), for `ros2 run mascot_sim trials`.

    ros2 run mascot_sim trials mascot_skills.train_trials:train3 --seeds 0:100 --workers 12 --camera --out train3.jsonl

Each robot runs its own train_agent; commands to its own driver stay on it, messages between the robots go through the
world's hotspot (late, lost, held in outages). The train runs +0.30 m, turns +90 deg, runs -0.20 m and turns -90 deg,
each move one plan. Judged on ground truth: each move done (not stopped), the distance within 3 % + 5 mm and the turn
within 2 deg of the plan beyond what the gyros explain (the train turns by the mean of its members' measures: their mean
scale error times the angle, uncalibrated up to 3 %: 2.7 deg of 90, and their mean bias times the turn's time, worst
0.1 deg/s), and at every moment no dock drawn more than 5 mm at the dock (a latched hook under the dock skill's hard
pull stays within that; turning, the latch's 3.3 mm play is taken up) and no hook forced open more than 5 deg.
"""
import math
import os
import signal
import sys

import numpy as np
from mascot_base.robot import DOCK_PITCH

MOVES = ((0.30, 0.0), (0.0, math.radians(90)), (-0.20, 0.0), (0.0, math.radians(-90)))
NET = ('latency_s', 'jitter_s', 'drop', 'spike', 'spike_s', 'outage_every_s', 'outage_s')


def _worldgen():
    from mascot_sim.trials import _sim_dir
    sys.path.insert(0, str(_sim_dir() / 'source'))
    import worldgen
    return worldgen


def train_world(seed, robots):
    """A random world around a docked train of `robots` (3: HEAD-CHEST-ABDOMEN, 2: HEAD-ABDOMEN) with room ahead and
    around it for the whole sequence (a train backing into a chair slips its wheels and its odometry counts on); every
    robot's own node drives it (net local), each camera off its mount by up to 2 deg."""
    from mascot_skills.trials import stress
    w = _worldgen().generate(seed, robots=robots, clear_ahead=0.6, clear_radius=0.6, size=(4.0, 6.0), stress=stress())
    w['sensors']['net']['local'] = list(w['robots'])
    g = np.random.default_rng(47_000 + seed)
    for r, c in w['robots'].items():
        res = g.normal(0, 0.3, 3)
        ce = c['camera_error_deg']
        c['mount_rpy_deg'] = [round(float(ce[0] + res[0]), 3), round(float(-ce[1] + res[1]), 3), round(float(ce[2] + res[2]), 3)]
    return w


DOCK_H = 0.088                                              # m: the hook and its catch above the base origin (floor)


def _rot(q):
    w, x, y, z = q.w, q.x, q.y, q.z
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _pair(ctx, a, b):
    """Follower b's dock against leader a's, in a's frame: (drawn m, across m). The dock points (half a pitch behind a's
    base, and ahead of b's, DOCK_H up) through each module's whole pose: a module tilting on a tile lip moves its
    floor-level origin against its neighbour's while the dock stays put. Level, this is the bases' distance - pitch."""
    pa, pb = ctx.truth[a].pose.pose, ctx.truth[b].pose.pose
    Ra, Rb = _rot(pa.orientation), _rot(pb.orientation)
    A = np.array([pa.position.x, pa.position.y, pa.position.z]) + Ra @ [-DOCK_PITCH / 2, 0.0, DOCK_H]
    B = np.array([pb.position.x, pb.position.y, pb.position.z]) + Rb @ [DOCK_PITCH / 2, 0.0, DOCK_H]
    d = Ra.T @ (B - A)
    return float(-d[0]), float(d[1])


def _same_instant(ctx, robots):
    """True when the latest ground truth of all robots is from the same simulation step: a pose one step (20 ms) older
    than its neighbour's puts a train at 0.08 m/s 1.6 mm off at that dock."""
    return len({(ctx.truth[r].header.stamp.sec, ctx.truth[r].header.stamp.nanosec) for r in robots}) == 1


def _agents(ctx, net_override=None):
    """Every member's train_agent, its network as the world's hotspot (net_override: robot -> net values instead).
    Returns (members, {robot: process}), or None when the simulation gives no ground truth."""
    w = ctx.world
    members = list(w['robots'])                             # head first (worldgen's order)
    net, procs = w['sensors']['net'], {}
    for i, r in enumerate(members):
        m = w['robots'][r]['mount_rpy_deg']
        args = ['--ros-args', '-p', f'robot:={r}', '-p', f'mount_rpy_deg:=[{m[0]},{m[1]},{m[2]}]', '-p', f'net_seed:={ctx.seed * 10 + i}']
        for k in NET:
            args += ['-p', f'net_{k}:={float({**net, **(net_override or {}).get(r, {})}.get(k, 0.0))}']
        no_imu = os.environ.get('MASCOT_NO_IMU', ','.join(d for d, s in (w['sensors'].get('dead') or {}).items() if 'imu' in s))
        args += ['-p', f'no_imu:={no_imu}'] if no_imu else []        # as the robots are told (MASCOT_NO_IMU= : not told)
        procs[r] = ctx.launch('mascot_skills', 'train_agent', *args)
    if not ctx.wait(20.0, until=lambda: all(r in ctx.truth for r in members)):
        return None
    ctx.wait(3.0)                                           # the agents up and subscribed
    return members, procs


def _docks(ctx, members):
    """(sample, drawn, hook): sample() records the largest dock gap (mm) and hook opening (deg) the ground truth shows."""
    pairs = list(zip(members, members[1:]))
    drawn = {f'{a}-{b}': 0.0 for a, b in pairs}
    hook = {a: 0.0 for a, _ in pairs}                       # the leaders' hooks, degrees open

    def sample():
        if not _same_instant(ctx, members):
            return
        for a, b in pairs:
            drawn[f'{a}-{b}'] = max(drawn[f'{a}-{b}'], _pair(ctx, a, b)[0] * 1000)
            j = ctx.truth_joints.get(a, {}).get('hook_joint')
            if j is not None:
                hook[a] = max(hook[a], math.degrees(j))
    return sample, drawn, hook


def _held(drawn, hook):
    return all(v <= 5.0 for v in drawn.values()) and all(v <= 5.0 for v in hook.values())


def train(ctx):
    from mascot_skills.train import run_plan
    started = _agents(ctx)
    if started is None:
        return dict(ok=False, error='no ground truth')
    members, _ = started
    pairs = list(zip(members, members[1:]))
    from mascot_sim.sim_bridge import robot_stress
    w = ctx.world
    gyro = [{**robot_stress(w.get('stress'), w.get('seed', 0), r), **w['robots'][r].get('stress', {})} for r in members]
    eff = lambda g: (1 + g.get('gyro_scale', 0.0)) / (1 + g.get('gyro_scale_est', 0.0)) - 1   # what calibration left
    scale = abs(float(np.mean([eff(g) for g in gyro])))
    warm = math.degrees(abs(float(np.mean([g.get('gyro_warm', 0.0) for g in gyro]))))   # the bias's warm-up drift
    sample, worst, hook = _docks(ctx, members)
    spin = lambda dt: ctx.wait(dt, every=sample)
    moves, ok = [], True
    for k, (dist, ang) in enumerate(MOVES):
        x0, y0, h0 = ctx.pose(members[0])
        t0 = ctx.t
        st = run_plan(ctx.node, members, distance_m=dist, angle_rad=ang, plan_id=ctx.seed * 10 + k, spin=spin)
        took = ctx.t - t0
        ctx.wait(0.5, every=sample)
        x1, y1, h1 = ctx.pose(members[0])
        done = len(st) == len(members) and all(s.state == 'done' for s in st.values())
        if ang:     # the gyro's error: its scale left by calibration, its bias re-estimated at the last standstill
            err = math.degrees(((h1 - h0) - ang + math.pi) % (2 * math.pi) - math.pi)   # (0.02 deg/s) and drifting
            bias = 0.02 + warm * math.exp(-t0 / 120.0) * took / 240.0                     # since (warm-up: mean over the move)
            good = done and abs(err) <= 2.0 + scale * abs(math.degrees(ang)) + bias * took
        else:
            moved = (x1 - x0) * math.cos(h0) + (y1 - y0) * math.sin(h0)
            err = (moved - dist) * 1000
            good = done and abs(err) <= 0.03 * abs(dist) * 1000 + 5.0
        moves.append(dict(move=k, done=done, error=round(err, 2), took_s=round(took, 1), states={r: (s.state, s.reason) for r, s in st.items()}))
        ok = ok and good
        if not done:
            break
    stretched = {j: round(v, 2) for j, v in worst.items()}
    ok = ok and _held(worst, hook)
    at_rest = {f'{a}-{b}': round(_pair(ctx, a, b)[0] * 1000, 2) for a, b in pairs}
    return dict(ok=bool(ok), moves=moves, max_stretch_mm=stretched, hook_open_deg={r: round(v, 2) for r, v in hook.items()},
                rest_gap_mm=at_rest, robots=len(members), gyro_scale_left=round(scale, 5), gyro_warm_dps=round(warm, 4))


def train3(ctx):
    return train(ctx)


def train2(ctx):
    return train(ctx)


train3.world = lambda seed: train_world(seed, 3)
train2.world = lambda seed: train_world(seed, 2)


def fault_world(seed, kind):
    """A three-robot train world with one member (drawn per seed) to fail in `kind` ways; drive_jam in the world file."""
    w = train_world(seed, 3)
    w['fault'] = dict(kind=kind, robot=str(np.random.default_rng(48_000 + seed).choice(list(w['robots']))))
    if kind == 'jam':
        w['robots'][w['fault']['robot']]['faults'] = ['drive_jam']
    return w


def fault(ctx):
    """One member fails in the first move (+0.30 m): deaf (hears nothing from the others), late (hears all of it 1.5 s
    late, after the plan's start), crash (its train_agent dies early enough that the others, hearing nothing from it
    for silent_max_s, 1.5 s, stop 0.5 s before the move's end) or jam (its wheels locked).
    Passes when the train stops as one and unharmed: deaf, late: no member moves (under 2 mm and 0.3 deg), no one says
    done, and run_plan gives up within 4 s of each of its 3 tries; crash, jam: every live member ends the plan aborted
    and all stand still a second later; always no dock drawn beyond 5 mm and no hook forced open beyond 5 deg."""
    from mascot_skills.train import LEAD_S, LIMITS, run_plan, trapezoid
    kind, victim = ctx.world['fault']['kind'], ctx.world['fault']['robot']
    over = {'deaf': {victim: dict(drop=1.0)}, 'late': {victim: dict(latency_s=1.5)}}.get(kind)
    started = _agents(ctx, over)
    if started is None:
        return dict(ok=False, error='no ground truth')
    members, procs = started
    sample, drawn, hook = _docks(ctx, members)
    p0 = {r: ctx.pose(r) for r in members}
    t_call, killed = ctx.t, []
    t_kill = LEAD_S + max(0.2, trapezoid(0.30, *LIMITS[len(members)][:2])[0] - 1.5 - 0.5)   # (at 0.08 m/s 2.6 s into it)

    def spin(dt):
        def every():
            sample()
            if kind == 'crash' and not killed and ctx.t >= t_call + t_kill:      # the plan starts LEAD_S after the call
                os.killpg(procs[victim].pid, signal.SIGKILL)
                killed.append(ctx.t)
        ctx.wait(dt, every=every)
    st = run_plan(ctx.node, members, distance_m=0.30, plan_id=ctx.seed * 10, spin=spin)
    t_back = ctx.t
    ctx.wait(1.0, every=sample)
    p1 = {r: ctx.pose(r) for r in members}
    ctx.wait(0.5, every=sample)
    p2 = {r: ctx.pose(r) for r in members}
    moved = {r: round(math.dist(p1[r][:2], p0[r][:2]) * 1000, 1) for r in members}
    turned = {r: round(abs(math.degrees(((p1[r][2] - p0[r][2]) + math.pi) % (2 * math.pi) - math.pi)), 2) for r in members}
    creep = {r: round(math.dist(p2[r][:2], p1[r][:2]) * 1000, 2) for r in members}
    states = {r: (s.state, s.reason) for r, s in st.items()}
    if kind in ('deaf', 'late'):
        good = (all(v < 2.0 for v in moved.values()) and all(v < 0.3 for v in turned.values())
                and not any(s.state == 'done' for s in st.values()) and t_back - t_call < 3 * (1.5 + 4.0))
    else:
        live = [r for r in members if not (kind == 'crash' and r == victim)]
        good = all(r in st and st[r].state == 'aborted' for r in live) and all(v < 1.0 for v in creep.values())
    return dict(ok=bool(good and _held(drawn, hook)), kind=kind, robot=victim, states=states, moved_mm=moved, turned_deg=turned,
                creep_mm=creep, returned_after_s=round(t_back - t_call, 2), killed_at_s=round(killed[0] - t_call, 2) if killed else None,
                max_stretch_mm={j: round(v, 2) for j, v in drawn.items()}, hook_open_deg={r: round(v, 2) for r, v in hook.items()})


def deaf(ctx):
    return fault(ctx)


def late(ctx):
    return fault(ctx)


def crash(ctx):
    return fault(ctx)


def jam(ctx):
    return fault(ctx)


for _f in (deaf, late, crash, jam):
    _f.world = (lambda kind: lambda seed: fault_world(seed, kind))(_f.__name__)
