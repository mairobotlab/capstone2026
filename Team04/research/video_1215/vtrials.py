"""Video trials (12-15): the skill trials of mascot_skills, run for the MASCOT explainer videos.

Each trial here is one of mascot_skills' own trials (same skill code, same judge), with two changes for a clear picture:
  - the world is emptied: no furniture, no other boxes (only the trial's own), the tower moved to a far corner unless the
    scene needs it;
  - the skill's phases are logged with their sim times (the action's feedback topic) and the time the skill ended (its
    status topic), so the video's captions follow what the skill did.
Driving scenes (no skill trial exists for them) run mascot_skills.train.run_plan, as the mission moves every unit.

Run through run_scene.sh (`trials vtrials:<name>`: the e86cf4e worktree's ROS install, this folder on PYTHONPATH, the
state log on). Every result row carries `video` = {start, phases, skill_end, trial_end} or {moves, trial_end}.
"""
import math

import numpy as np

SKILL_END = (4, 5, 6)                               # action_msgs/GoalStatus: succeeded, canceled, aborted


def _far_tower(w, robots_xy, keep=False):
    """Move the tower to the arena corner farthest from the robots (out of the close-up), unless the scene needs it."""
    if keep or not w.get('tower'):
        return
    sx, sy = w['arena']['size']
    corners = [(x * (sx / 2 - 0.25), y * (sy / 2 - 0.25)) for x in (-1, 1) for y in (-1, 1)]
    cx, cy = max(corners, key=lambda c: min(math.dist(c, p) for p in robots_xy))
    w['tower'].update(x=round(cx, 4), y=round(cy, 4))


def strip(w, keep_boxes=(), keep_tower=False, index_keys=('box', 'aboard_box', 'box_b')):
    """No furniture, only the boxes in keep_boxes (the trial's own; its indices re-numbered), the tower far away."""
    keep = sorted(keep_boxes)
    new = {old: k for k, old in enumerate(keep)}
    w['boxes'] = [w['boxes'][i] for i in keep]
    w['obstacles'] = []
    t = w.get('trial', {})
    for key in index_keys:
        if key in t:
            t[key] = new[t[key]]
    if 'boxes' in t:
        t['boxes'] = [new[i] for i in t['boxes']]
    _far_tower(w, [(c['x'], c['y']) for c in w['robots'].values()], keep_tower)
    w['video'] = True
    return w


def _record(ctx, action, cls):
    """[(t, phase, gap_mm)] each time the skill's feedback phase changes, and {'end': t} once its goal ends."""
    from action_msgs.msg import GoalStatusArray
    phases, end = [], {}

    def fb(msg):
        f = msg.feedback
        if not phases or phases[-1][1] != f.phase:
            phases.append((round(ctx.t, 2), f.phase, round(float(getattr(f, 'gap_mm', float('nan'))), 1)))

    def st(msg):
        if 'end' not in end and any(s.status in SKILL_END for s in msg.status_list):
            end['end'] = round(ctx.t, 2)
    ctx.node.create_subscription(cls.Impl.FeedbackMessage, f'{action}/_action/feedback', fb, 50)
    ctx.node.create_subscription(GoalStatusArray, f'{action}/_action/status', st, 10)
    return phases, end


def _wrap(fn, action, cls):
    """The skill trial fn, its phases and end time recorded."""
    def run(ctx):
        a = action(ctx) if callable(action) else action
        phases, end = _record(ctx, a, cls)
        t0 = ctx.t
        res = fn(ctx)
        res['video'] = dict(start=round(t0, 2), phases=phases, skill_end=end.get('end'), trial_end=round(ctx.t, 2))
        return res
    return run


# ------------------------------------------------------------------------------------------------ docking
def _dock():
    from mascot_interfaces.action import Dock, Undock
    from mascot_skills import trials as T
    return T, Dock, Undock


def dock_ha(ctx):
    T, Dock, _ = _dock()
    return _wrap(T.dock, lambda c: f"/{c.world['trial']['follower']}/dock", Dock)(ctx)


def dock_join(ctx):
    T, Dock, _ = _dock()
    return _wrap(T.dock, lambda c: f"/{c.world['trial']['follower']}/dock", Dock)(ctx)


def undock_ha(ctx):
    T, _, Undock = _dock()
    return _wrap(T.undock, lambda c: f"/{c.world['trial']['follower']}/undock", Undock)(ctx)


def undock_hc_a(ctx):
    T, _, Undock = _dock()
    return _wrap(T.undock, lambda c: f"/{c.world['trial']['follower']}/undock", Undock)(ctx)


def _dock_world(cfg):
    def world(seed):
        from mascot_skills.trials import dock_cfg_world
        return strip(dock_cfg_world(seed, cfg))
    return world


def _undock_world(cfg):
    def world(seed):
        from mascot_skills.trials import undock_world
        return strip(undock_world(seed, cfg, stuck=0.0))     # (the hook works: no stuck-servo fault in a demo)
    return world


dock_ha.world, dock_join.world = _dock_world('ha'), _dock_world('join')
undock_ha.world, undock_hc_a.world = _undock_world('ha'), _undock_world('hc_a')


# ------------------------------------------------------------------------------------------------ loading
def _load_world(robots, tier, standing=True):
    """load_world's train and box (the first of seed + 100000 k with this tier and pose), alone in an empty world."""
    def world(seed):
        from mascot_skills.load_trials import load_world
        for k in range(200):
            w = load_world(seed + 100_000 * k, robots)
            t = w['trial']
            if t['tier'] == tier and t['standing'] == standing and abs(t['yaw_to_train_deg']) <= 12.0:
                break                                       # (standing: a face toward the train, as the mission lines up)
        else:
            raise RuntimeError(f'no tier {tier} world')
        return strip(w, keep_boxes=[t['box']])
    return world


def _load(ctx):
    from mascot_interfaces.action import LoadBox
    from mascot_skills.load_trials import load
    return _wrap(load, '/head/load_box', LoadBox)(ctx)


def load_t1(ctx):
    return _load(ctx)


def load_t2(ctx):
    return _load(ctx)


def load_t3(ctx):
    return _load(ctx)


load_t1.world, load_t2.world, load_t3.world = _load_world(2, 1), _load_world(2, 2), _load_world(3, 3)


def load_second(ctx):
    """Two loads in a row (load_trials.load2x): box A, then box B with A aboard."""
    from mascot_interfaces.action import LoadBox
    from mascot_skills.load_trials import load2x
    return _wrap(load2x, '/head/load_box', LoadBox)(ctx)


def _load2x_world(seed):
    from mascot_skills.load_trials import load2x_world
    for k in range(200):
        w = load2x_world(seed + 100_000 * k)
        if w['boxes'][w['trial']['box']]['upright']:          # A standing too: both are tipped, then loaded
            break
    t = w['trial']
    return strip(w, keep_boxes=[t['box'], t['box_b']])


load_second.world = _load2x_world


# ------------------------------------------------------------------------------------------------ unloading
def _unload_world(robots, tiers):
    def world(seed):
        from mascot_skills.load_trials import unload_world
        for k in range(200):
            w = unload_world(seed + 1000 * k, robots)
            if sorted(w['trial']['tiers']) == sorted(tiers):
                break
        else:
            raise RuntimeError(f'no {tiers} world')
        return strip(w, keep_boxes=w['trial']['boxes'], keep_tower=True)
    return world


def unload_2(ctx):
    from mascot_interfaces.action import Unload
    from mascot_skills.load_trials import unload
    return _wrap(unload, '/abdomen/unload', Unload)(ctx)


def unload_3(ctx):
    return unload_2(ctx)


unload_2.world, unload_3.world = _unload_world(2, [1, 1]), _unload_world(3, [3])


# ------------------------------------------------------------------------------------------------ driving
DRIVE = ((0.40, 0.0), (0.0, math.radians(90)), (0.30, 0.0), (0.0, math.radians(-90)), (-0.30, 0.0))   # m, rad
CARRY = ((0.50, 0.0), (0.0, math.radians(90)), (0.40, 0.0), (0.0, math.radians(-90)), (0.30, 0.0))


def _drive(ctx, moves):
    """The train (one module alone, or docked) drives the moves, each one plan of mascot_skills.train.run_plan."""
    from mascot_skills.train import run_plan
    from mascot_skills.train_trials import _agents
    started = _agents(ctx)
    if started is None:
        return dict(ok=False, error='no ground truth')
    members, _ = started
    done, log = True, []
    for k, (dist, ang) in enumerate(moves):
        t0 = ctx.t
        st = run_plan(ctx.node, members, distance_m=dist, angle_rad=ang, plan_id=ctx.seed * 10 + k, spin=lambda dt: ctx.wait(dt))
        ok = len(st) == len(members) and all(s.state == 'done' for s in st.values())
        log.append(dict(move=k, distance_m=dist, angle_deg=round(math.degrees(ang), 1), t0=round(t0, 2), t1=round(ctx.t, 2), done=ok))
        done = done and ok
        if not ok:
            break
        ctx.wait(1.0)
    return dict(ok=bool(done), members=members, video=dict(moves=log, trial_end=round(ctx.t, 2)))


def _room(w, need=1.1):
    """Every robot at least `need` m from every wall."""
    sx, sy = w['arena']['size']
    return all(sx / 2 - abs(c['x']) >= need and sy / 2 - abs(c['y']) >= need for c in w['robots'].values())


def _drive_world(robots, alone=None):
    """train_world's docked train (3 or 2 robots), or one module of the three-robot train alone (`alone`), room around."""
    def world(seed):
        from mascot_skills.train_trials import train_world
        for k in range(200):
            w = train_world(seed + 100_000 * k, robots)
            if alone:
                w['robots'] = {alone: w['robots'][alone]}
                w['sensors']['net']['local'] = [alone]
            if _room(w):
                break
        return strip(w)
    return world


def drive_h(ctx):
    return _drive(ctx, DRIVE)


def drive_c(ctx):
    return _drive(ctx, DRIVE)


def drive_a(ctx):
    return _drive(ctx, DRIVE)


def drive_2(ctx):
    return _drive(ctx, DRIVE)


def drive_3(ctx):
    return _drive(ctx, DRIVE)


drive_h.world, drive_c.world, drive_a.world = _drive_world(3, 'head'), _drive_world(3, 'chest'), _drive_world(3, 'abdomen')
drive_2.world, drive_3.world = _drive_world(2), _drive_world(3)


def _carry_world(robots, tiers):
    """unload_world's train with boxes in its passage, the tower far away, room around (transport, no unloading)."""
    def world(seed):
        from mascot_skills.load_trials import unload_world
        for k in range(400):
            w = unload_world(seed + 1000 * k, robots)
            if sorted(w['trial']['tiers']) == sorted(tiers) and _room(w):
                break
        else:
            raise RuntimeError(f'no {tiers} world with room')
        return strip(w, keep_boxes=w['trial']['boxes'])
    return world


def carry_2(ctx):
    return _drive(ctx, CARRY)


def carry_3(ctx):
    return _drive(ctx, CARRY)


carry_2.world, carry_3.world = _carry_world(2, [1, 1]), _carry_world(3, [3])

SCENES = ('dock_ha', 'dock_join', 'undock_ha', 'undock_hc_a', 'load_t1', 'load_t2', 'load_t3', 'load_second', 'unload_2',
          'unload_3', 'drive_h', 'drive_c', 'drive_a', 'drive_2', 'drive_3', 'carry_2', 'carry_3')


# ------------------------------------------------------------------------------- a mission without furniture (video 28)
def mission_free(ctx):
    """The v3 learned arm's mission (mascot_mission.trials.staged_sets_v2, as research/v2_20261123/v3/mj/mascot/
    run_trial.sh runs it) in its layout's world with the furniture taken out: the boxes, the tower and the robots' start
    are the layout's. The mission nodes get no furniture from the layout either way (only its arena, robots, units and
    delivery radius), so the furniture's absence is the only change."""
    from mascot_mission import trials as T
    return T.staged_sets_v2(ctx)


def _free_world(seed):
    from mascot_mission import trials as T
    w = T.sets_world_v2(seed)
    w['obstacles'] = []
    return w


mission_free.world = _free_world
