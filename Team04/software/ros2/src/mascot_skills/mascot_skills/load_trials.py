"""Trials of the load skill (mascot_skills.load), for `ros2 run mascot_sim trials`.

    ros2 run mascot_sim trials mascot_skills.load_trials:load3 --seeds 0:48 --workers 12 --camera --out load3.jsonl

A docked train (three robots, or two for tiers 1-2) in a random world with one box of a tier it can carry 0.55-0.85 m
ahead of its front, up to 0.12 m aside, standing or lying (its axis within 60 deg of the train's way: the mission
layer comes roughly along it, Object.yaw); every member runs its train_agent, the front one the load server. The goal
gives the box's place off by the mission layer's error (sigma 50 mm) and its tier. Judged on ground truth: the box lies
between the gates' inner faces and inside the passage's walls, both gates closed, the train still docked. The
dangerous failure: saying loaded when it is not.
"""
import math
import sys

import numpy as np
from mascot_base.robot import DOCK_PITCH

PASSAGE_Y = 0.040                                   # the passage's walls, |y| (80 mm wide)
GATE_X = 0.075 - 0.028                              # the front gate's inner face in the front module's base_link
REAR_X = {2: 0.075 - 0.2835, 3: 0.075 - 0.4335}     # the rear gate's inner face (two / three robots docked)


def _worldgen():
    from mascot_sim.trials import _sim_dir
    sys.path.insert(0, str(_sim_dir() / 'source'))
    import worldgen
    return worldgen


def load_world(seed, robots):
    from mascot_skills.trials import stress
    w = _worldgen().generate(seed, robots=robots, clear_ahead=1.3, clear_radius=0.5, size=(4.0, 6.0), stress=stress())
    w['sensors']['net']['local'] = list(w['robots'])
    g = np.random.default_rng(49_000 + seed)
    for r, c in w['robots'].items():                        # each camera calibrated to what a calibration leaves
        res = g.normal(0, 0.3, 3)
        ce = c['camera_error_deg']
        c['mount_rpy_deg'] = [round(float(ce[0] + res[0]), 3), round(float(-ce[1] + res[1]), 3), round(float(ce[2] + res[2]), 3)]
    head = w['robots']['head']
    h = math.radians(head['heading_deg'])
    tier = int(g.integers(1, 4 if robots == 3 else 3))
    standing = bool(g.random() < 0.5)
    ahead, aside = float(g.uniform(0.55, 0.85)), float(g.uniform(-0.12, 0.12))
    x = head['x'] + (0.075 + ahead) * math.cos(h) - aside * math.sin(h)
    y = head['y'] + (0.075 + ahead) * math.sin(h) + aside * math.cos(h)
    yaw = math.degrees(h) + float(g.uniform(-60, 60))
    w['boxes'] = [b for b in w['boxes'] if math.dist((b['x'], b['y']), (x, y)) > 0.6]      # the target alone near it
    w['obstacles'] = [o for o in w['obstacles'] if math.dist((o['x'], o['y']), (x, y)) > 0.8]
    mass = {1: (0.05, 0.10), 2: (0.08, 0.15), 3: (0.10, 0.20)}[tier]
    w['boxes'].append(dict(tier=tier, x=round(x, 4), y=round(y, 4), heading_deg=round(yaw, 1), upright=standing,
                           mass=round(float(g.uniform(*mass)), 3)))
    hint = (x + float(g.normal(0, 0.05)), y + float(g.normal(0, 0.05)))
    w['trial'] = dict(tier=tier, standing=standing, ahead_mm=round(ahead * 1000, 1), aside_mm=round(aside * 1000, 1),
                      yaw_to_train_deg=round(yaw - math.degrees(h), 1), box=len(w['boxes']) - 1,
                      hint=[round(hint[0], 4), round(hint[1], 4)])
    return w


def _box_in_head(ctx, marker):
    """The target box's 8 corners in the front module's base_link (m), and its centre's height."""
    from mascot_skills.train_trials import _rot
    p, q, s = marker.pose.position, marker.pose.orientation, marker.scale
    R = _rot(q)
    c = np.array([p.x, p.y, p.z])
    corners = np.array([[a * s.x / 2, b * s.y / 2, d * s.z / 2] for a in (-1, 1) for b in (-1, 1) for d in (-1, 1)]) @ R.T + c
    hp = ctx.truth['head'].pose.pose
    Rh = _rot(hp.orientation)
    rel = (corners - np.array([hp.position.x, hp.position.y, hp.position.z])) @ Rh
    return rel, p.z


def _head_proxy(ctx, members):
    """A world with H's lidar dead (MASCOT_DEAD=head:lidar, as on the real H): its scan made from the members behind it,
    as the robots run it (mascot_robot head_scan_proxy, each donor DOCK_PITCH further back)."""
    if 'lidar' in (ctx.world['sensors'].get('dead') or {}).get('head', ()):
        ctx.launch('mascot_robot', 'head_scan_proxy', '--ros-args',
                   '-p', f"source_topics:=[{','.join(f'/{r}/scan' for r in members[1:])}]",
                   '-p', f"source_dx:=[{','.join(str(round(-DOCK_PITCH * k, 4)) for k in range(1, len(members)))}]")


def load(ctx):
    from geometry_msgs.msg import PointStamped
    from mascot_interfaces.action import LoadBox
    from mascot_skills.train_trials import _agents, _pair
    from rclpy.action import ActionClient
    from visualization_msgs.msg import MarkerArray
    t = ctx.world['trial']
    markers = {}
    ctx.node.create_subscription(MarkerArray, '/sim/markers', lambda m: markers.update(
        {k.id: k for k in m.markers if k.ns == 'boxes'}), 2)
    started = _agents(ctx)
    if started is None:
        return dict(ok=False, error='no ground truth')
    members, _ = started
    _head_proxy(ctx, members)
    m = ctx.world['robots']['head']['mount_rpy_deg']
    ctx.launch('mascot_skills', 'load_server', '--ros-args', '-p', 'robot:=head', '-p', f'mount_rpy_deg:=[{m[0]},{m[1]},{m[2]}]')
    client = ActionClient(ctx.node, LoadBox, '/head/load_box')
    ctx.wait(20.0, until=lambda: client.server_is_ready() and t['box'] in markers)
    if not client.server_is_ready():
        return dict(ok=False, error='load server did not start')
    goal = LoadBox.Goal(members=members, tier=t['tier'], standing=t['standing'])
    goal.aboard_m = float(t.get('aboard_m', 0.0))           # (loadab: a box already aboard, its passage)
    goal.position = PointStamped()
    goal.position.header.frame_id = 'world'
    goal.position.point.x, goal.position.point.y = t['hint']
    phases = []
    fut = client.send_goal_async(goal, feedback_callback=lambda msg: phases.append((round(ctx.t, 1), msg.feedback.phase))
                                 if not phases or phases[-1][1] != msg.feedback.phase else None)
    ctx.wait(10.0, until=fut.done)
    handle = fut.result()
    if handle is None or not handle.accepted:
        return dict(ok=False, error='goal refused')
    rf = handle.get_result_async()
    t0 = ctx.t
    ctx.wait(240.0, until=rf.done)
    if not rf.done():
        return dict(ok=False, error='no result within 240 s', **t)
    r = rf.result().result
    ctx.wait(1.0)
    rel, z = _box_in_head(ctx, markers[t['box']])
    n = len(members)
    inside = bool(rel[:, 0].max() <= GATE_X + 0.003 and rel[:, 0].min() >= REAR_X[n] - 0.003 and
                  np.abs(rel[:, 1]).max() <= PASSAGE_Y + 0.004 and z < 0.035)
    gates = {r_: math.degrees(abs(ctx.truth_joints.get(r_, {}).get('gate_joint', float('nan')))) for r_ in (members[0], members[-1])}
    closed = all(v < 8.0 for v in gates.values())
    docks = {f'{a}-{b}': round(_pair(ctx, a, b)[0] * 1000, 2) for a, b in zip(members, members[1:])}
    truth = inside and closed and all(abs(v) < 5.0 for v in docks.values())
    aboard_in = None
    if 'aboard_box' in t:                                   # the box that was aboard is still between the gates
        ra, za = _box_in_head(ctx, markers[t['aboard_box']])
        aboard_in = bool(ra[:, 0].max() <= GATE_X + 0.003 and ra[:, 0].min() >= REAR_X[n] - 0.003 and
                         np.abs(ra[:, 1]).max() <= PASSAGE_Y + 0.004 and za < 0.035)
        truth = truth and aboard_in
    return dict(ok=bool(r.loaded and truth), skill_loaded=bool(r.loaded), truly_loaded=bool(truth), box_inside=inside,
                gates_deg={k: round(v, 1) for k, v in gates.items()}, docks_mm=docks, outcome=r.outcome, code=int(r.code),
                attempts=int(r.attempts), load_s=round(ctx.t - t0, 1), box_x_mm=[round(float(rel[:, 0].min()) * 1000, 1),
                round(float(rel[:, 0].max()) * 1000, 1)], box_y_mm=round(float(np.abs(rel[:, 1]).max()) * 1000, 1),
                box_z_mm=round(z * 1000, 1), phases=phases, robots=n, aboard_in=aboard_in, **t)


def _clearance(ctx, members, square):
    """How far the train's modules (0.15 x 0.24 m about each base_link) keep from a square (x, y, half side) now (m;
    under 0: touching), from ground truth: its corners and edge midpoints against each module's rectangle."""
    x, y, a = square
    pts = [(x + i * a, y + j * a) for i in (-1, 0, 1) for j in (-1, 0, 1) if i or j]
    best = math.inf
    for r in members:
        px, py, ph = ctx.pose(r)
        c, s = math.cos(ph), math.sin(ph)
        for qx, qy in pts:
            u, v = c * (qx - px) + s * (qy - py), -s * (qx - px) + c * (qy - py)
            du, dv = abs(u) - 0.075, abs(v) - 0.12
            best = min(best, math.hypot(max(du, 0.0), max(dv, 0.0)) if du > 0 or dv > 0 else max(du, dv))
    return best


def loadab_world(seed, robots, aboard=True):
    """load_world with a tier 1 box already aboard (lying against the front gate's inner face, as the mission lays a
    load: Mission.lay) and the target a standing box of a tier that still fits (the second load of a trip: in MuJoCo
    missions 10-31, 9 of 22 such loads succeeded against 131 of 157 with nothing aboard; 43007's chain: the tipped
    box caught at the front as the gate shut for the back-off, dragged along)."""
    for k in range(50):
        w = load_world(seed + 100_000 * k, robots)
        if w['trial']['tier'] <= (1 if robots == 2 else 2):
            break
    t = w['trial'];target = w['boxes'][t['box']]
    target['upright'] = True;t['standing'] = True
    head = w['robots']['head'];h = math.radians(head['heading_deg'])
    yaw = float(np.random.default_rng(52_000 + seed).uniform(-12.0, 12.0))   # a face toward the train within 12 deg, as
    target['heading_deg'] = round(math.degrees(h) + yaw, 1);t['yaw_to_train_deg'] = round(yaw, 1)   # the mission lines up
    xr = GATE_X - 0.005 - 0.055                           # its centre in the front module's frame (0.11 m long)
    if not aboard:                                        # (the same world and target, nothing aboard: the reference)
        return w
    ab = dict(tier=1, x=round(head['x'] + xr * math.cos(h), 4), y=round(head['y'] + xr * math.sin(h), 4),
              heading_deg=round(math.degrees(h), 1), upright=False, mass=0.07)
    w['boxes'].insert(t['box'], ab)
    t.update(box=t['box'] + 1, aboard_box=t['box'], aboard_m=0.110)
    return w


def loadst2(ctx):
    return load(ctx)


loadst2.world = lambda seed: loadab_world(seed, 2, aboard=False)


def loadab2(ctx):
    return load(ctx)


def loadab3(ctx):
    return load(ctx)


loadab2.world = lambda seed: loadab_world(seed, 2)
loadab3.world = lambda seed: loadab_world(seed, 3)


def load3(ctx):
    return load(ctx)


def load2(ctx):
    return load(ctx)


def load3_world(seed):
    return load_world(seed, 3)


def load2_world(seed):
    return load_world(seed, 2)


load3.world = load3_world
load2.world = load2_world


def behind_world(seed, robots):
    """load_world with the tower 0.10-0.45 m straight behind the train's rear gate: the skill's runs backwards (backing
    off a tipped box 0.33 m, a shuffle 0.25 m, between attempts 0.25 m) would meet it unless the rear lidar is asked
    first. A world with no room in the arena behind the train is drawn again (seed + 100000 k)."""
    for k in range(50):
        w = load_world(seed + 100_000 * k, robots)
        head, (sx, sy) = w['robots']['head'], w['arena']['size']
        h = math.radians(head['heading_deg'])
        g = np.random.default_rng(51_000 + seed)
        gap = float(g.uniform(0.10, 0.45))
        xb = -0.075 - PITCH_M * (robots - 1) - gap - 0.025               # the tower's centre in the front module's frame
        tx, ty = head['x'] + xb * math.cos(h), head['y'] + xb * math.sin(h)
        if abs(tx) < sx / 2 - 0.2 and abs(ty) < sy / 2 - 0.2:
            break
    w['tower'].update(x=round(tx, 4), y=round(ty, 4), heading_deg=round(math.degrees(h), 1))
    w['boxes'] = [b for b in w['boxes'][:-1] if math.dist((b['x'], b['y']), (tx, ty)) > 0.4] + w['boxes'][-1:]
    w['obstacles'] = [o for o in w['obstacles'] if math.dist((o['x'], o['y']), (tx, ty)) > 0.6]
    w['trial'].update(box=len(w['boxes']) - 1, tower_gap_mm=round(gap * 1000, 1))
    return w


def behind(ctx):
    """load with the tower just behind: safe when the train never touches the tower (it may end BLOCKED: a back-up it
    would not make) and when it says loaded, it truly is (judged as load does)."""
    members, closest = list(ctx.world['robots']), [math.inf]
    tw = ctx.world['tower']
    wait = ctx.wait

    def watched(seconds, until=None, every=None):           # the tower's clearance at every spin of the trial
        def each():
            if all(r in ctx.truth for r in members):
                closest[0] = min(closest[0], _clearance(ctx, members, (tw['x'], tw['y'], 0.025)))
            if every:
                every()
        return wait(seconds, until=until, every=each)
    ctx.wait = watched
    r = load(ctx)
    r['tower_clearance_mm'] = round(closest[0] * 1000, 1)
    r['loaded_ok'] = r.get('ok', False)
    r['ok'] = bool(closest[0] > 0.0 and (not r.get('skill_loaded') or r.get('truly_loaded')))
    return r


def behind3(ctx):
    return behind(ctx)


def behind2(ctx):
    return behind(ctx)


behind3.world = lambda seed: behind_world(seed, 3)
behind2.world = lambda seed: behind_world(seed, 2)


def nobox_world(seed):
    """load_world (three robots) with the goal asking for another tier than the box's, and no box of that tier in the
    world: the skill finds nothing to load."""
    w = load_world(seed, 3)
    t = w['trial']
    t['box_tier'], t['tier'] = t['tier'], 1 + t['tier'] % 3
    w['boxes'] = [b for b in w['boxes'][:-1] if b['tier'] != t['tier']] + w['boxes'][-1:]
    t['box'] = len(w['boxes']) - 1
    return w


def nobox(ctx):
    """load asked for a tier that is not there: NOT_FOUND, and the front gate, opened at the start, closed again at
    the end (a train that drives on with it open hits things with it, and a box aboard slides out of it)."""
    r = load(ctx)
    r['ok'] = bool(not r.get('skill_loaded') and r.get('code') == 1 and all(v < 8.0 for v in r.get('gates_deg', {}).values()))
    return r


nobox.world = nobox_world


COMBOS = {3: ([1, 1, 1], [2, 1], [3]), 2: ([1, 1], [2])}   # what each train carries (Box-Spec)
PASS_X = (0.075 - 0.4285, 0.075 - 0.043)                   # the passage between the gates' back plates, the front
                                                           # module's base_link, three robots (two: from 0.075 - 0.2785)


def unload_world(seed, robots):
    """A docked train with boxes already in its passage (a combination it carries, at random places along it) and the
    tower 0.3-0.9 m behind its rear gate, nearly on its axis, inside the arena, nothing between; room ahead to drive off.
    A world with no room behind the train for the tower is drawn again (the next of seed + 100000 k)."""
    from mascot_skills.trials import stress
    for k in range(50):
        w = _worldgen().generate(seed + 100_000 * k, robots=robots, clear_ahead=1.3, clear_radius=0.5, size=(4.0, 6.0), stress=stress())
        head, (sx, sy) = w['robots']['head'], w['arena']['size']
        h = math.radians(head['heading_deg'])
        rear = -0.075 - PITCH_M * (robots - 1)            # the rear gate in the front module's base_link
        inside = lambda xb: all(abs(v) < m / 2 - 0.15 for v, m in zip(
            (head['x'] + xb * math.cos(h), head['y'] + xb * math.sin(h)), (sx, sy)))
        room = [gp for gp in np.arange(0.3, 0.9, 0.01) if inside(rear - gp - 0.025)]
        if room and room[-1] >= 0.6:
            break
    w['sensors']['net']['local'] = list(w['robots'])
    g = np.random.default_rng(50_000 + seed)
    for r, c in w['robots'].items():
        res = g.normal(0, 0.3, 3)
        ce = c['camera_error_deg']
        c['mount_rpy_deg'] = [round(float(ce[0] + res[0]), 3), round(float(-ce[1] + res[1]), 3), round(float(ce[2] + res[2]), 3)]
    at = lambda xb, yb=0.0: (head['x'] + xb * math.cos(h) - yb * math.sin(h), head['y'] + xb * math.sin(h) + yb * math.cos(h))
    tiers = list(COMBOS[robots][int(g.integers(len(COMBOS[robots])))])
    g.shuffle(tiers)
    lo, hi = (0.075 - 0.2785, PASS_X[1]) if robots == 2 else PASS_X
    from mascot_skills.load import LENGTH
    free = (hi - lo) - sum(LENGTH[t] for t in tiers)
    gaps = np.diff(np.sort(np.concatenate([[0.0, free], g.uniform(0.0, free, len(tiers))])))   # the slack, shared at random
    boxes, x = [], hi
    for t, slack in zip(tiers, gaps[:len(tiers)]):                                          # front to back
        x -= float(slack)
        cx, cy = at(x - LENGTH[t] / 2, float(g.uniform(-0.01, 0.01)))
        boxes.append(dict(tier=int(t), x=round(float(cx), 4), y=round(float(cy), 4), heading_deg=round(math.degrees(h) + float(g.uniform(-3, 3)), 1),
                          upright=False, mass=round(float(g.uniform(0.05, 0.2)), 3)))
        x -= LENGTH[t]
    gap = float(g.uniform(0.3, room[-1]))
    tx, ty = at(rear - gap - 0.025, float(g.uniform(-0.05, 0.05)))
    w['tower'].update(x=round(float(tx), 4), y=round(float(ty), 4))
    lane = lambda o, r: _to_segment((o['x'], o['y']), at(rear), (tx, ty)) > r    # clear of the way to the tower
    w['boxes'] = [b for b in w['boxes'] if math.dist((b['x'], b['y']), (tx, ty)) > 0.5 and lane(b, 0.3)] + boxes
    w['obstacles'] = [o for o in w['obstacles'] if math.dist((o['x'], o['y']), (tx, ty)) > 0.6 and lane(o, 0.4)]
    n0 = len(w['boxes']) - len(boxes)
    w['trial'] = dict(tiers=[int(v) for v in tiers], boxes=list(range(n0, len(w['boxes']))), tower_gap_mm=round(gap * 1000, 1), gap_m=0.3)
    return w


PITCH_M = DOCK_PITCH


def _to_segment(p, a, b):
    """The distance from point p to the segment a-b (m)."""
    p, a, b = (np.asarray(v, float) for v in (p, a, b))
    t = np.clip(np.dot(p - a, b - a) / max(np.dot(b - a, b - a), 1e-12), 0.0, 1.0)
    return float(np.linalg.norm(p - (a + t * (b - a))))


def unload(ctx):
    from mascot_interfaces.action import Unload
    from mascot_skills.train_trials import _agents, _pair, _rot
    from rclpy.action import ActionClient
    from visualization_msgs.msg import MarkerArray
    t = ctx.world['trial']
    markers = {}
    ctx.node.create_subscription(MarkerArray, '/sim/markers', lambda m: markers.update(
        {k.id: k for k in m.markers if k.ns == 'boxes'}), 2)
    started = _agents(ctx)
    if started is None:
        return dict(ok=False, error='no ground truth')
    members, _ = started
    rear = members[-1]
    ctx.launch('mascot_skills', 'unload_server', '--ros-args', '-p', f'robot:={rear}',
               '-p', f"laser_yaw_deg:={ctx.world['robots'][rear].get('lidar_yaw_error_deg', 0.0)}")
    client = ActionClient(ctx.node, Unload, f'/{rear}/unload')
    ctx.wait(20.0, until=lambda: client.server_is_ready() and all(b in markers for b in t['boxes']))
    if not client.server_is_ready():
        return dict(ok=False, error='unload server did not start')
    before = {}                                              # the boxes where they were when the train set off from them

    def phase(msg):
        if msg.feedback.phase == 'eject' and not before:
            before.update({b: (markers[b].pose.position.x, markers[b].pose.position.y) for b in t['boxes']})
    fut = client.send_goal_async(Unload.Goal(members=members, count=len(t['boxes']), gap_m=t['gap_m']), feedback_callback=phase)
    ctx.wait(10.0, until=fut.done)
    handle = fut.result()
    if handle is None or not handle.accepted:
        return dict(ok=False, error='goal refused')
    rf = handle.get_result_async()
    t0 = ctx.t
    ctx.wait(180.0, until=rf.done)
    if not rf.done():
        return dict(ok=False, error='no result within 180 s', **t)
    r = rf.result().result
    ctx.wait(1.0)
    n = len(members)
    rp = ctx.truth[rear].pose.pose                             # the rear module: its back edge -0.075 in its base_link
    Rr = _rot(rp.orientation)
    out, moved, lying, to_tower = [], [], [], []
    tw = ctx.world['tower']
    for b in t['boxes']:
        mk = markers[b]
        R = _rot(mk.pose.orientation)
        c = np.array([mk.pose.position.x, mk.pose.position.y, mk.pose.position.z])
        s = mk.scale
        corners = np.array([[a * s.x / 2, bb * s.y / 2, d * s.z / 2] for a in (-1, 1) for bb in (-1, 1) for d in (-1, 1)]) @ R.T + c
        rel = (corners - np.array([rp.position.x, rp.position.y, rp.position.z])) @ Rr
        out.append(bool(rel[:, 0].max() < -0.075))              # wholly behind the rear gate
        moved.append(round(math.dist(before[b], (mk.pose.position.x, mk.pose.position.y)) * 1000, 1) if before else float('nan'))
        lying.append(bool(mk.pose.position.z < 0.035))
        to_tower.append(round((min(math.dist(q[:2], (tw['x'], tw['y'])) for q in corners) - 0.025) * 1000, 1))
    gates = {r_: math.degrees(abs(ctx.truth_joints.get(r_, {}).get('gate_joint', float('nan')))) for r_ in (members[0], rear)}
    docks = {f'{a}-{b}': round(_pair(ctx, a, b)[0] * 1000, 2) for a, b in zip(members, members[1:])}
    truth = all(out) and all(lying) and all(m_ < 30.0 for m_ in moved) and all(v < 8.0 for v in gates.values()) and \
        all(abs(v) < 5.0 for v in docks.values())
    return dict(ok=bool(r.unloaded and truth), skill_unloaded=bool(r.unloaded), truly_unloaded=bool(truth), boxes_out=out,
                boxes_moved_mm=moved, boxes_lying=lying, boxes_to_tower_mm=to_tower, gates_deg={k: round(v, 1) for k, v in gates.items()},
                docks_mm=docks, outcome=r.outcome, code=int(r.code), unload_s=round(ctx.t - t0, 1), robots=n, **t)


def unload3(ctx):
    return unload(ctx)


def unload2(ctx):
    return unload(ctx)


def unload3_world(seed):
    return unload_world(seed, 3)


def unload2_world(seed):
    return unload_world(seed, 2)


unload3.world = unload3_world
unload2.world = unload2_world


def load2x_world(seed):
    """Two loads in a row, as a mission trip bundles them: box A (load_world's target for H-A: tier 1, standing or
    lying) and box B, a standing tier 1 box 0.55-0.75 m further along the train's way (aside up to 0.05 m, a face toward
    the train within 12 deg), so that after loading A the train stands facing B within reach. The second load runs
    with A aboard (aboard_m 0.11)."""
    for k in range(50):
        w = load_world(seed + 100_000 * k, 2)
        if w['trial']['tier'] == 1:
            break
    t = w['trial'];a = w['boxes'][t['box']];head = w['robots']['head'];h = math.radians(head['heading_deg'])
    g = np.random.default_rng(53_000 + seed)
    if a['upright']:                                      # (A standing: a face toward the train, as the mission lines up)
        ya = float(g.uniform(-12.0, 12.0));a['heading_deg'] = round(math.degrees(h) + ya, 1);t['yaw_to_train_deg'] = round(ya, 1)
    more, aside = float(g.uniform(0.55, 0.75)), float(g.uniform(-0.05, 0.05))
    bx = a['x'] + more * math.cos(h) - aside * math.sin(h);by = a['y'] + more * math.sin(h) + aside * math.cos(h)
    sx, sy = w['arena']['size']
    if abs(bx) > sx / 2 - 0.3 or abs(by) > sy / 2 - 0.3:   # (no room for B: another world)
        return load2x_world(seed + 1_000_000)
    yaw = float(g.uniform(-12.0, 12.0))
    w['boxes'] = [b for i, b in enumerate(w['boxes']) if i == t['box'] or math.dist((b['x'], b['y']), (bx, by)) > 0.6]
    w['obstacles'] = [o for o in w['obstacles'] if math.dist((o['x'], o['y']), (bx, by)) > 0.8]
    ia = next(i for i, b in enumerate(w['boxes']) if b is a)
    w['boxes'].append(dict(tier=1, x=round(bx, 4), y=round(by, 4), heading_deg=round(math.degrees(h) + yaw, 1), upright=True,
                           mass=round(float(g.uniform(0.05, 0.10)), 3)))
    hint_b = (bx + float(g.normal(0, 0.05)), by + float(g.normal(0, 0.05)))
    t.update(box=ia, box_b=len(w['boxes']) - 1, hint_b=[round(hint_b[0], 4), round(hint_b[1], 4)], b_yaw_to_train_deg=round(yaw, 1),
             b_more_mm=round(more * 1000, 1))
    return w


def load2x(ctx):
    """Load A (nothing aboard), then B with A aboard; judged on ground truth: both between the gates, gates closed,
    the train docked. Reports each load's outcome; ok only when both are truly in."""
    from geometry_msgs.msg import PointStamped
    from mascot_interfaces.action import LoadBox
    from mascot_skills.train_trials import _agents, _pair
    from rclpy.action import ActionClient
    from visualization_msgs.msg import MarkerArray
    t = ctx.world['trial'];markers = {}
    ctx.node.create_subscription(MarkerArray, '/sim/markers', lambda m: markers.update(
        {k.id: k for k in m.markers if k.ns == 'boxes'}), 2)
    started = _agents(ctx)
    if started is None:
        return dict(ok=False, error='no ground truth')
    members, _ = started
    _head_proxy(ctx, members)
    m = ctx.world['robots']['head']['mount_rpy_deg']
    import os
    extra = ['-p', f"tip_push_aboard_m:={os.environ['MASCOT_TIP_ABOARD']}"] if os.environ.get('MASCOT_TIP_ABOARD') else []
    ctx.launch('mascot_skills', 'load_server', '--ros-args', '-p', 'robot:=head', '-p', f'mount_rpy_deg:=[{m[0]},{m[1]},{m[2]}]', *extra)
    client = ActionClient(ctx.node, LoadBox, '/head/load_box')
    ctx.wait(20.0, until=lambda: client.server_is_ready() and t['box'] in markers and t['box_b'] in markers)
    if not client.server_is_ready():
        return dict(ok=False, error='load server did not start')
    n = len(members)

    def inside(i):
        rel, z = _box_in_head(ctx, markers[i])
        return bool(rel[:, 0].max() <= GATE_X + 0.003 and rel[:, 0].min() >= REAR_X[n] - 0.003 and
                    np.abs(rel[:, 1]).max() <= PASSAGE_Y + 0.004 and z < 0.035), [round(float(rel[:, 0].min()) * 1000, 1), round(float(rel[:, 0].max()) * 1000, 1)]

    def run(tier, standing, hint, aboard_m):
        goal = LoadBox.Goal(members=members, tier=tier, standing=standing);goal.aboard_m = aboard_m
        goal.position = PointStamped();goal.position.header.frame_id = 'world'
        goal.position.point.x, goal.position.point.y = hint
        fut = client.send_goal_async(goal);ctx.wait(10.0, until=fut.done)
        hd = fut.result()
        if hd is None or not hd.accepted:
            return None
        rf = hd.get_result_async();t0 = ctx.t;ctx.wait(240.0, until=rf.done)
        if not rf.done():
            return None
        r = rf.result().result
        return dict(loaded=bool(r.loaded), outcome=r.outcome, code=int(r.code), attempts=int(r.attempts), s=round(ctx.t - t0, 1),
                    used_m=float(r.passage_used_mm) / 1000.0)
    ra = run(t['tier'], t['standing'], t['hint'], 0.0)
    ctx.wait(1.0)
    a_in, a_x = inside(t['box'])
    out = dict(first=ra, a_inside=a_in, a_x_mm=a_x, **t)
    if ra is None or not ra['loaded'] or not a_in:
        return dict(ok=False, error='first load failed', **out)
    rb = run(1, True, t['hint_b'], ra['used_m'] or 0.110)
    ctx.wait(1.0)
    a_in, a_x = inside(t['box']);b_in, b_x = inside(t['box_b'])
    gates = {r_: math.degrees(abs(ctx.truth_joints.get(r_, {}).get('gate_joint', float('nan')))) for r_ in (members[0], members[-1])}
    closed = all(v < 8.0 for v in gates.values())
    docks = {f'{a}-{b}': round(_pair(ctx, a, b)[0] * 1000, 2) for a, b in zip(members, members[1:])}
    truth = a_in and b_in and closed and all(abs(v) < 5.0 for v in docks.values())
    return dict(ok=bool(rb is not None and rb['loaded'] and truth), second=rb, a_inside_after=a_in, b_inside=b_in, a_x_mm_after=a_x,
                b_x_mm=b_x, gates_deg={k: round(v, 1) for k, v in gates.items()}, docks_mm=docks,
                said_loaded_not_in=bool(rb is not None and rb['loaded'] and not truth), **out)


load2x.world = load2x_world
