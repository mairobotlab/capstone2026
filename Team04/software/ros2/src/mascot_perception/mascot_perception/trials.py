"""Trials of the perception nodes for `ros2 run mascot_sim trials` (each in its own random world, judged on ground truth).

    ros2 run mascot_sim trials mascot_perception.trials:sweep --seeds 0:100 --workers 12 --out sweep.jsonl
"""
import math
import sys


def _worldgen():
    from mascot_sim.trials import _sim_dir
    sys.path.insert(0, str(_sim_dir() / 'source'))
    import worldgen
    return worldgen


def sweep_world(seed):
    """A random world (boxes standing; chairs, bags, tables) around the docked train; each lidar with its unit's zero
    error and scan-field flatness (worldgen); the runner's stress profile. The trial commands HEAD as a node on it would."""
    import os
    w = _worldgen().generate(seed, stress=os.environ.get('MASCOT_STRESS', 'nominal'))
    w['sensors']['net']['local'] = ['head']
    return w


def turn_world(seed):
    """sweep_world with HEAD on its own (where the train's head was)."""
    w = sweep_world(seed)
    w['robots'] = {'head': w['robots']['head']}
    return w


def sweep(ctx, reach=1.5, gate=0.06, turn=True):
    """scan_candidates while HEAD, on its own, turns once on the spot (0.4 rad/s, stopped on its odometry; turn=True), or
    on all three lidars of the docked train standing still for 3 s (turn=False; one lidar cannot see through the other
    modules). Passes when every standing tier 2/3 box and the tower within `reach` is a confirmed candidate (within
    `gate` of its centre). Also reports the confirmed candidates that are neither, by what they are."""
    from geometry_msgs.msg import PoseArray, Twist
    from nav_msgs.msg import Odometry
    got, odom = {}, {}
    robots = list(ctx.world['robots'])                     # HEAD alone, or the docked train: every lidar (each sees round
    for r in robots:                                       # the others but not through them)
        ctx.node.create_subscription(PoseArray, f'/{r}/box_candidates', lambda m, r=r: got.update({r: m}), 5)
        ctx.launch('mascot_perception', 'scan_candidates', '--ros-args', '-p', f'robot:={r}', '-p', f"train:=[{','.join(robots)}]")
    ctx.node.create_subscription(Odometry, '/head/odom', lambda m: odom.update(m=m), 20)
    if not ctx.wait(20.0, until=lambda: len(got) == len(robots) and 'm' in odom and all(r in ctx.truth for r in robots)):
        return dict(ok=False, error='scan_candidates did not start')
    start = {r: ctx.pose(r) for r in robots}               # each robot's odometry frame starts where it stood
    mid = ctx.pose('head' if turn else 'chest')[:2]

    def yaw():
        q = odom['m'].pose.pose.orientation
        return 2 * math.atan2(q.z, q.w)

    turned, last = [0.0], [yaw()]

    def step():
        y = yaw()
        turned[0] += (y - last[0] + math.pi) % (2 * math.pi) - math.pi
        last[0] = y
        tw = Twist()
        tw.angular.z = max(0.1, min(0.4, 2.0 * (2 * math.pi - turned[0])))
        ctx.publisher('/head/cmd_vel', Twist).publish(tw)
    if turn:
        ctx.wait(40.0, until=lambda: turned[0] >= 2 * math.pi, every=step)
    else:
        ctx.wait(3.0)
    ctx.wait(1.5, every=lambda: ctx.publisher('/head/cmd_vel', Twist).publish(Twist()))
    found = []
    for r in robots:
        x0, y0, h0 = start[r]
        c, s = math.cos(h0), math.sin(h0)
        found += [(x0 + c * p.position.x - s * p.position.y, y0 + s * p.position.x + c * p.position.y) for p in got[r].poses]
    w = ctx.world
    things = [('tower', w['tower'])] + [(f"tier{b['tier']}", b) for b in w['boxes'] if b['upright']]
    near = lambda o: math.dist((o['x'], o['y']), mid)
    want = [(tag, o) for tag, o in things if tag != 'tier1' and near(o) <= reach]
    dist = lambda o: min((math.dist((o['x'], o['y']), f) for f in found), default=math.inf)
    missed = [dict(tag=tag, range_m=round(near(o), 2), nearest_mm=round(dist(o) * 1000)) for tag, o in want if dist(o) > gate]
    errs = [round(dist(o) * 1000, 1) for tag, o in want if dist(o) <= gate]
    other = [f for i, f in enumerate(found) if all(math.dist(f, (o['x'], o['y'])) > gate for _, o in things)
             and all(math.dist(f, g) > gate for g in found[:i])]            # the same thing seen by two robots: once
    kinds = {}
    for f in other:
        k = _what(w, f)
        kinds[k] = kinds.get(k, 0) + 1
    t1 = [dict(range_m=round(near(o), 2), found=dist(o) <= gate) for tag, o in things if tag == 'tier1' and near(o) <= reach]
    return dict(ok=not missed, wanted=len(want), missed=missed, err_mm=errs, other_confirmed=len(other), other_kinds=kinds, tier1=t1,
                turned_deg=round(math.degrees(turned[0]), 1), cone_deg=w['robots']['head']['lidar_cone_deg'])


def _things(w):
    """Every thing in a world as (kind, tier, standing, x, y, radius): boxes, the tower, chair and table legs, bags."""
    out = [('box', b['tier'], b['upright'], b['x'], b['y'], 0.03 if b['upright'] else 0.03 + 0.05 * b['tier']) for b in w['boxes']]
    out.append(('tower', 0, True, w['tower']['x'], w['tower']['y'], 0.04))
    for o in w['obstacles']:
        c, s = math.cos(math.radians(o['heading_deg'])), math.sin(math.radians(o['heading_deg']))
        if o['kind'] in ('chair', 'table'):
            sz = o.get('size', (0.40, 0.40, 0.45) if o['kind'] == 'chair' else (1.2, 0.6, 0.72))
            inset = 0.02 if o['kind'] == 'chair' else o.get('leg', 0.045)
            for a in (-1, 1):
                for b in (-1, 1):
                    u, v = a * (sz[0] / 2 - inset), b * (sz[1] / 2 - inset)
                    out.append((f"{o['kind']} leg", 0, False, o['x'] + c * u - s * v, o['y'] + s * u + c * v, 0.03))
        elif o['kind'] == 'bag':
            sz = o.get('size', (0.30, 0.15, 0.35))
            out.append(('bag', 0, False, o['x'], o['y'], math.hypot(sz[0], sz[1]) / 2))
    return out


def identify_world(seed):
    """HEAD on its own, 0.5-0.9 m from a random thing (a box standing or lying, the tower, a chair or table leg, a bag),
    facing it within 20 deg, in a random world (a third of the boxes lying, half the clutter in box-like colours)."""
    import os
    import numpy as np
    g = np.random.default_rng(47_000 + seed)
    w = _worldgen().generate(seed, robots=0, lying=0.33, stress=os.environ.get('MASCOT_STRESS', 'nominal'))
    w['sensors']['net']['local'] = ['head']
    sx, sy = w['arena']['size']
    things = _things(w)
    for _ in range(2000):
        k, _t, _s, tx, ty, _r = things[int(g.integers(len(things)))]
        d, a = float(g.uniform(0.5, 0.9)), float(g.uniform(-math.pi, math.pi))
        x, y = tx + d * math.cos(a), ty + d * math.sin(a)
        if abs(x) < sx / 2 - 0.25 and abs(y) < sy / 2 - 0.25 and all(math.hypot(x - q[3], y - q[4]) > q[5] + 0.20 for q in things):
            break
    else:
        raise RuntimeError(f'world {seed}: no room near anything')
    head = math.degrees(a + math.pi) + float(g.uniform(-20, 20))
    ce = [round(float(np.clip(g.normal(0, 0.8), -2, 2)), 2) for _ in range(3)]
    w['robots'] = {'head': dict(x=round(x, 4), y=round(y, 4), heading_deg=round(head, 2), camera_error_deg=ce,
                                wheel_gain=[round(float(g.normal(1, 0.05)), 3) for _ in range(2)],
                                lidar_yaw_error_deg=round(float(np.clip(g.normal(0, 0.5), -1.5, 1.5)), 2),
                                lidar_cone_deg=round(float(g.uniform(-1.5, 1.5)), 2))}
    w['trial'] = dict(target=k, mount_rpy_deg=[round(ce[0] + g.normal(0, 0.3), 3), round(-ce[1] + g.normal(0, 0.3), 3),
                                               round(ce[2] + g.normal(0, 0.3), 3)])
    return w


def identify(ctx, reach=1.0, gate=0.08):
    """HEAD looks once round on the spot, 20 deg at a time (0.25 rad/s) and still for 1 s between (the camera places
    things only from steady looks: turning over a tile's seam the robot rocks), with `objects` on its lidar and camera
    (calibrated to within the residual a calibration leaves). Every object it reports within `reach` is judged against the truth nearest to
    it: a box of that tier lying or standing as said, the tower, or (obstacle) no box there. The dangerous mistakes: a
    box of the wrong tier, a box or tower where there is none. Also: boxes called obstacles, and the boxes and the tower
    within reach not identified (with what they are and how far, to look into)."""
    from geometry_msgs.msg import Twist
    from mascot_interfaces.msg import Objects
    from nav_msgs.msg import Odometry
    got, odom = {}, {}
    m = ctx.world['trial']['mount_rpy_deg']
    ctx.node.create_subscription(Objects, '/head/objects', lambda msg: got.update(m=msg), 5)
    ctx.node.create_subscription(Odometry, '/head/odom', lambda msg: odom.update(m=msg), 20)
    ctx.launch('mascot_perception', 'objects', '--ros-args', '-p', 'robot:=head', '-p', 'train:=[head]', '-p', f'mount_rpy_deg:=[{m[0]},{m[1]},{m[2]}]')
    if not ctx.wait(30.0, until=lambda: 'm' in got and 'm' in odom and 'head' in ctx.truth):
        return dict(ok=False, error='objects did not start')
    x0, y0, h0 = ctx.pose('head')
    yaw = lambda: 2 * math.atan2(odom['m'].pose.pose.orientation.z, odom['m'].pose.pose.orientation.w)
    turned, last, stop = [0.0], [yaw()], dict(next=math.radians(20), until=-1.0)

    def step():
        y = yaw()
        turned[0] += (y - last[0] + math.pi) % (2 * math.pi) - math.pi
        last[0] = y
        if turned[0] >= stop['next']:                   # 20 deg on: stand still 1 s and look
            stop['next'] += math.radians(20)
            stop['until'] = ctx.t + 1.0
        tw = Twist()
        tw.angular.z = 0.25 if ctx.t >= stop['until'] else 0.0
        ctx.publisher('/head/cmd_vel', Twist).publish(tw)
    ctx.wait(90.0, until=lambda: turned[0] >= 2 * math.pi, every=step)
    ctx.wait(2.0, every=lambda: ctx.publisher('/head/cmd_vel', Twist).publish(Twist()))
    w = ctx.world
    c, s = math.cos(h0), math.sin(h0)
    rep = [dict(xy=(x0 + c * o.x - s * o.y, y0 + s * o.x + c * o.y), kind=o.kind, tier=o.tier, standing=o.standing) for o in got['m'].objects]
    truth = [dict(kind=k, tier=t, standing=st, xy=(x, y), r=rad) for k, t, st, x, y, rad in _things(w)]
    near = lambda o: math.dist(o['xy'], (x0, y0))
    tol = lambda o: gate + 0.12 * near(o) ** 2           # a camera-only position is off by up to about this (pitch error)
    tally, bad, missed, errs = {}, [], [], []
    for r in rep:
        if r['kind'] == 'unknown' or near(r) > reach + gate:
            continue
        t = min(truth, key=lambda q: math.dist(q['xy'], r['xy']) - q['r'])
        off = max(0.0, math.dist(t['xy'], r['xy']) - (t['r'] if t['kind'] not in ('box', 'tower') else 0.0))
        box = t['kind'] in ('box', 'tower') and off < tol(r) + (0.05 if not t['standing'] else 0.0)   # a lying box's centre: less sure
        if r['kind'] == 'obstacle':
            k = 'box called obstacle' if box else 'obstacle right'
        elif not box:
            k = f"{r['kind']} where there is none ({t['kind'] if off < tol(r) + 0.05 else 'nothing'} there)"
        elif (r['kind'], r['tier']) != (t['kind'], t['tier']):
            k = 'wrong tier or kind'
        elif r['standing'] != t['standing']:
            k = 'standing/lying wrong'
        else:
            k = f"{r['kind']} right"
            errs.append(round(off * 1000, 1))
        tally[k] = tally.get(k, 0) + 1
        if 'none' in k or 'wrong' in k or 'called' in k:
            bad.append(dict(what=k, said=(r['kind'], r['tier'], r['standing']), truth=(t['kind'], t['tier'], t['standing']),
                            off_mm=round(off * 1000), range_m=round(near(r), 2)))
    for t in truth:
        if t['kind'] not in ('box', 'tower') or near(t) > reach:
            continue
        ok = any(r['kind'] == t['kind'] and r['tier'] == t['tier'] and math.dist(r['xy'], t['xy']) < tol(t) + 0.05 for r in rep)
        if not ok:
            said = min(rep, key=lambda r: math.dist(r['xy'], t['xy']), default=None)
            missed.append(dict(truth=(t['kind'], t['tier'], t['standing']), range_m=round(near(t), 2),
                               nearest=None if said is None else (said['kind'], said['tier'], round(math.dist(said['xy'], t['xy']) * 1000))))
    dangerous = sum(v for k, v in tally.items() if 'none' in k or 'wrong' in k)
    return dict(ok=dangerous == 0 and not missed, dangerous=dangerous, tally=tally, bad=bad, missed=missed, err_mm=errs,
                target=ctx.world['trial']['target'], wanted=sum(t['kind'] in ('box', 'tower') and near(t) <= reach for t in truth),
                turned_deg=round(math.degrees(turned[0]), 1),
                cone_deg=w['robots']['head']['lidar_cone_deg'])


identify.world = identify_world


def _what(w, p, tol=0.06):
    """What a confirmed candidate at p really is: a chair or table leg, a bag, the wall, or nothing known."""
    for o in w['obstacles']:
        c, s = math.cos(math.radians(o['heading_deg'])), math.sin(math.radians(o['heading_deg']))
        dx, dy = p[0] - o['x'], p[1] - o['y']
        u, v = c * dx + s * dy, -s * dx + c * dy                     # in the obstacle's own frame
        if o['kind'] in ('chair', 'table'):
            sz = o.get('size', (0.40, 0.40, 0.45) if o['kind'] == 'chair' else (1.2, 0.6, 0.72))
            inset = 0.02 if o['kind'] == 'chair' else o.get('leg', 0.045)
            if any(math.dist((u, v), (a * (sz[0] / 2 - inset), b * (sz[1] / 2 - inset))) < tol for a in (-1, 1) for b in (-1, 1)):
                return f"{o['kind']} leg"
        elif o['kind'] == 'bag':
            sz = o.get('size', (0.30, 0.15, 0.35))
            if abs(u) < sz[0] / 2 + tol and abs(v) < sz[1] / 2 + tol:
                return 'bag'
    sx, sy = w['arena']['size']
    if abs(p[0]) > sx / 2 - 0.10 or abs(p[1]) > sy / 2 - 0.10:
        return 'wall'
    return 'unexplained'


sweep.world = turn_world


def still(ctx):
    """sweep() with the docked train standing still."""
    return sweep(ctx, turn=False)


still.world = sweep_world
