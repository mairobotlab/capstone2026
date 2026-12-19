"""Random MASCOT worlds: the world files the ROS bridge (sim_bridge world:=...) and the perception data set read.

The demo floor is part of a lecture room: an arena 3-6 m on each side (its walls stand for the room), the robots
start docked in a train, a known number of boxes of random tiers stand upright (some may lie), one tower marks the
unload spot, chairs and bags stand around (some in colours close to the box colours). Light, floor colour,
friction, box mass, motor strength, sensor mounting errors, camera image quality and network latency are drawn
from ranges, so a skill that passes many worlds does not depend on one lucky setting.

    python simulation/source/worldgen.py --seed 7 --boxes 4 --out /tmp/world.yaml
"""
import argparse, math, sys
import numpy as np
import yaml

PITCH = 0.150                          # docked module pitch
SPAWN_PITCH = PITCH + 0.0002           # docked modules spawn 0.2 mm apart, positions to 0.01 mm: the docking faces touch at
                                       # 150 mm, and a rounding overlap of 0.03 mm threw a pair apart with 863 N at start
# The same as mascot_sim.PALETTE / TOWER_SIZE (checked by --selftest). Not imported: in a ROS process 'mascot_sim' is the
# bridge package, and this module stays light (numpy + yaml).
PALETTE = dict(tier1=(0.80, 0.08, 0.08, 1), tier2=(0.95, 0.80, 0.08, 1), tier3=(0.08, 0.25, 0.80, 1), tower=(0.10, 0.55, 0.20, 1))
TOWER_SIZE = (0.05, 0.05, 0.15)
TRAIN = ('head', 'chest', 'abdomen')


def generate(seed, n_boxes=None, robots=3, lying=0.0, clutter=1.0, distractors=0.5, size=(3.0, 6.0), clear_ahead=0.0, palette=None,
             keep_clear=(), tables=0.3, stress='nominal', clear_radius=0.16):
    """One world dict. robots: 3 or 2 (a docked train; 2 = head + abdomen) or 0 (none: the caller places its own). lying: chance a box lies.
    clutter: mean number of chairs and bags per 10 m2 (tables: this many times as many tables, 30-50 mm legs as wide as
    a box). distractors: chance a clutter item wears a box-like colour.
    clear_ahead: keep this many metres in front of the train free (and inside the arena), clear_radius (m) around its
    line (a train that turns and backs up on it sweeps more than its own width). palette: tier1..3 and tower
    colours (rgba); default mascot_sim.PALETTE. Distractors take hues near these. keep_clear: (x, y, radius) spots to
    leave empty, where the caller will put its own robots (with robots=0). stress: 'nominal', 'worst' or 'off': the
    drives, batteries, gyros and servos of real robots (drawn per robot by the bridge, sim_bridge.robot_stress) and a
    phone hotspot's latency spikes and outages."""
    palette = {**PALETTE, **(palette or {})}
    g = np.random.default_rng(seed)
    sx, sy = (round(float(g.uniform(*size)), 2) for _ in range(2))
    taken = [tuple(k) for k in keep_clear]                  # (x, y, radius) footprints already placed

    def place(r, margin=0.30, tries=500):
        """A free spot for a footprint of radius r, margin from the walls and from everything placed."""
        for _ in range(tries):
            x, y = g.uniform(-sx / 2 + r + margin, sx / 2 - r - margin), g.uniform(-sy / 2 + r + margin, sy / 2 - r - margin)
            if all(math.hypot(x - a, y - b) > r + c + margin for a, b, c in taken):
                taken.append((x, y, r))
                return float(x), float(y)
        raise RuntimeError(f'world {seed}: no room for a footprint of {r} m')

    w = dict(seed=int(seed), arena=dict(size=[sx, sy], wall_height=0.3))
    if robots:
        names = TRAIN if robots == 3 else ('head', 'abdomen')
        n = len(names)
        for _ in range(500):                               # the train: n modules in a row, one footprint per module
            h = g.uniform(-math.pi, math.pi)
            x0, y0 = g.uniform(-sx / 2 + 0.6, sx / 2 - 0.6), g.uniform(-sy / 2 + 0.6, sy / 2 - 0.6)
            pts = [(x0 - i * PITCH * math.cos(h), y0 - i * PITCH * math.sin(h)) for i in range(n)]
            lane = [(x0 + d * math.cos(h), y0 + d * math.sin(h)) for d in np.arange(0.15, clear_ahead + 0.15, 0.1)] if clear_ahead else []
            if (all(abs(x) < sx / 2 - 0.4 and abs(y) < sy / 2 - 0.4 for x, y in pts) and
                    all(abs(x) < sx / 2 - max(0.4, clear_radius) and abs(y) < sy / 2 - max(0.4, clear_radius) for x, y in lane)):
                break
        taken += [(x, y, 0.16) for x, y in pts] + [(x, y, clear_radius) for x, y in lane]
        spawn = [(x0 - i * SPAWN_PITCH * math.cos(h), y0 - i * SPAWN_PITCH * math.sin(h)) for i in range(n)]
        w['robots'] = {r: dict(x=round(x, 5), y=round(y, 5), heading_deg=round(math.degrees(h), 2),
                               wheel_gain=[round(float(g.normal(1, 0.05)), 3) for _ in range(2)],
                               camera_error_deg=[round(float(np.clip(g.normal(0, 0.8), -2, 2)), 2) for _ in range(3)],
                               lidar_yaw_error_deg=round(float(np.clip(g.normal(0, 0.5), -1.5, 1.5)), 2))
                       for r, (x, y) in zip(names, spawn)}
    n_boxes = int(g.integers(2, 7)) if n_boxes is None else n_boxes
    mass = {1: (0.05, 0.09), 2: (0.09, 0.14), 3: (0.14, 0.20)}
    w['boxes'] = []
    for _ in range(n_boxes):
        tier = int(g.integers(1, 4))
        x, y = place(0.08 + 0.05 * tier, margin=0.35)         # room to tip it and to drive over it
        w['boxes'].append(dict(tier=tier, x=round(x, 4), y=round(y, 4), heading_deg=round(float(g.uniform(-180, 180)), 1),
                               upright=bool(g.random() >= lying), mass=round(float(g.uniform(*mass[tier])), 3)))
    tx, ty = place(0.06, margin=0.35)
    w['tower'] = dict(x=round(tx, 4), y=round(ty, 4), size=list(TOWER_SIZE), heading_deg=round(float(g.uniform(0, 90)), 1))
    box_like = [tuple(palette[k][:3]) for k in ('tier1', 'tier2', 'tier3', 'tower')]
    w['obstacles'] = []
    for _ in range(g.poisson(clutter * sx * sy / 10)):
        kind = 'chair' if g.random() < 0.6 else 'bag'
        try:
            x, y = place(0.30 if kind == 'chair' else 0.20, margin=0.15)
        except RuntimeError:
            break
        if g.random() < distractors:                      # near a box colour: hue shifted, a little darker or paler
            c = np.clip(np.array(box_like[g.integers(len(box_like))]) * g.uniform(0.7, 1.1) + g.uniform(-0.08, 0.08, 3), 0, 1)
        else:
            c = g.uniform(0.1, 0.6, 3) if g.random() < 0.5 else np.full(3, g.uniform(0.1, 0.8))
        w['obstacles'].append(dict(kind=kind, x=round(x, 4), y=round(y, 4), heading_deg=round(float(g.uniform(0, 360)), 1),
                                   rgba=[round(float(v), 3) for v in c] + [1]))
    tilt, az = math.radians(g.uniform(0, 40)), g.uniform(0, 2 * math.pi)
    tint = g.uniform(0.93, 1.07, 3)
    w['appearance'] = dict(
        light=dict(diffuse=[round(float(v), 3) for v in tint * g.uniform(0.35, 0.7)],
                   ambient=[round(float(g.uniform(0.1, 0.3)), 3)] * 3,
                   dir=[round(math.sin(tilt) * math.cos(az), 3), round(math.sin(tilt) * math.sin(az), 3), round(-math.cos(tilt), 3)]),
        headlight=[round(float(g.uniform(0.0, 0.1)), 3)] * 3,
        floor_rgba=[round(float(v), 3) for v in np.clip(g.uniform(0.5, 0.8) * g.uniform(0.95, 1.05, 3), 0, 1)] + [1],
        palette={k: [float(x) for x in v] for k, v in palette.items()})
    w['physics'] = dict(mu_box_floor=round(float(g.uniform(0.55, 0.8)), 3), mu_wheel=round(float(g.uniform(0.6, 0.9)), 3),
                        mu_skid=round(float(g.uniform(0.1, 0.25)), 3), mu_robot_box=round(float(g.uniform(0.25, 0.45)), 3))
    w['sensors'] = dict(
        camera=dict(gain=round(float(g.uniform(0.75, 1.25)), 3), wb=[round(float(v), 3) for v in g.uniform(0.92, 1.08, 3)],
                    blur=round(float(g.uniform(0.0, 1.0)), 2), noise=round(float(g.uniform(1.0, 4.0)), 2),
                    shot=round(float(g.uniform(0.0, 0.5)), 3), latency_s=round(float(g.uniform(0.05, 0.15)), 3)),
        lidar=dict(dropout=round(float(g.uniform(0.0, 0.03)), 4)),
        net=dict(latency_s=round(float(g.uniform(0.0, 0.03)), 4), jitter_s=round(float(g.uniform(0.0, 0.02)), 4),
                 drop=round(float(g.uniform(0.0, 0.02)), 4)))
    g2 = np.random.default_rng([int(seed), 2])            # later additions draw here, so every world above stays as it was
    for r in w.get('robots') or {}:
        w['robots'][r]['lidar_cone_deg'] = round(float(g2.uniform(-1.5, 1.5)), 2)   # C1 scan-field flatness: 0-1.5 deg
    for _ in range(g2.poisson(tables * clutter * sx * sy / 10)):
        try:
            x, y = place(0.67, margin=0.10)
        except RuntimeError:
            break
        c = [0.15, 0.15, 0.15] if g2.random() < 0.4 else [0.6, 0.6, 0.62] if g2.random() < 0.5 else [0.45, 0.3, 0.18]
        w['obstacles'].append(dict(kind='table', x=round(x, 4), y=round(y, 4), heading_deg=round(float(g2.uniform(0, 180)), 1),
                                   size=[round(float(g2.uniform(1.0, 1.6)), 2), round(float(g2.uniform(0.5, 0.8)), 2), 0.72],
                                   leg=round(float(g2.uniform(0.03, 0.05)), 3), round=bool(g2.random() < 0.4), rgba=c + [1]))
    base, _, one = str(stress).partition('+')             # nominal+<factor>: one group at its worst (sim_bridge.FACTORS)
    g4 = np.random.default_rng([int(seed), 4])            # the stress profile's floor: tiles and their seams
    if base in ('nominal', 'worst'):
        worst = base == 'worst' or one == 'seams'
        tile = 0.45 if worst else round(float(g4.uniform(0.3, 0.6)), 3)
        n = [int(math.ceil(s / tile)) + 1 for s in (sx, sy)]
        top = 1.0 if worst else 0.5
        w['floor'] = dict(tile_m=tile, origin=[round(float(g4.uniform(0, tile)), 3) for _ in range(2)],
                          seam_mm=[[round(float(top if worst else g4.uniform(0, top)), 2) for _ in range(k)] for k in n])
    g3 = np.random.default_rng([int(seed), 3])            # the stress profile's network draws
    if base in ('nominal', 'worst'):
        w['stress'] = stress
        net = w['sensors']['net']
        if base == 'worst' or one == 'net':
            net.update(latency_s=0.03, jitter_s=0.02, drop=0.02, spike=0.05, spike_s=0.3, outage_every_s=20.0, outage_s=0.8)
        else:                                             # a phone hotspot: some messages 0.1-0.3 s late, 0.2-0.8 s outages
            net.update(spike=round(float(g3.uniform(0.01, 0.05)), 3), spike_s=round(float(g3.uniform(0.1, 0.3)), 3),
                       outage_every_s=round(float(g3.uniform(20, 60)), 1), outage_s=round(float(g3.uniform(0.2, 0.8)), 2))
    return w


def parts(o):
    """An obstacle's solid parts as mascot_sim builds them (chair legs r 12 mm 0.18 m off its middle, table legs at the
    top's corners less a leg, a bag's box, a post): a distance function of a floor point (x, y) each."""
    x, y, h = o['x'], o['y'], math.radians(o.get('heading_deg', 0.0))
    at = lambda u, v: (x + u * math.cos(h) - v * math.sin(h), y + u * math.sin(h) + v * math.cos(h))
    if o['kind'] == 'chair':
        s = o.get('size', (0.40, 0.40, 0.45))
        return [lambda p, q=at(i * (s[0] / 2 - 0.02), j * (s[1] / 2 - 0.02)): math.dist(p, q) - 0.012 for i in (-1, 1) for j in (-1, 1)]
    if o['kind'] == 'table':
        s, lw = o.get('size', (1.2, 0.6, 0.72)), o.get('leg', 0.045)
        return [lambda p, q=at(i * (s[0] / 2 - lw), j * (s[1] / 2 - lw)): math.dist(p, q) - lw / 2 for i in (-1, 1) for j in (-1, 1)]
    if o['kind'] == 'bag':
        s = o.get('size', (0.30, 0.15, 0.35))

        def bag(p):
            u, v = math.cos(h) * (p[0] - x) + math.sin(h) * (p[1] - y), -math.sin(h) * (p[0] - x) + math.cos(h) * (p[1] - y)
            return math.hypot(max(abs(u) - s[0] / 2, 0.0), max(abs(v) - s[1] / 2, 0.0))
        return [bag]
    r = o.get('size', (0.025, 0.72))[0]
    return [lambda p: math.dist(p, (x, y)) - r]


def clearance(w, p):
    """m from floor point p to the nearest wall or piece of furniture (parts)."""
    sx, sy = w['arena']['size']
    return min([sx / 2 - abs(p[0]), sy / 2 - abs(p[1])] + [f(p) for o in w.get('obstacles', []) for f in parts(o)])


def boxes_clear(w, seed, clear=0.5, apart=0.61, tower=1.0, tries=4000, near_tower=False):
    """The operating rule (the user's, 2026-10-13: boxes stand 0.5 m or more from walls and furniture): each box nearer
    than `clear` to them (clearance) moved to a random spot that is not, `apart` from every other box, `tower` from the
    tower, 0.6 m from every robot, and off every footprint as check has them (not under a table); drawn from its own
    stream (seed, 5), so the rest of the world stays as it was. near_tower: a box within `tower` of the tower moved
    too (a fixed number of boxes: none is left out for needing no transport). Returns the indices of the boxes moved."""
    g = np.random.default_rng([int(seed), 5])
    sx, sy = w['arena']['size']
    robots = [(r['x'], r['y']) for r in (w.get('robots') or {}).values()]
    t = (w['tower']['x'], w['tower']['y']) if w.get('tower') else None
    moved = []
    for i, b in enumerate(w['boxes']):
        if clearance(w, (b['x'], b['y'])) >= clear and not (near_tower and t is not None and math.dist((b['x'], b['y']), t) < tower):
            continue
        for _ in range(tries):
            p = (float(g.uniform(-sx / 2 + clear, sx / 2 - clear)), float(g.uniform(-sy / 2 + clear, sy / 2 - clear)))
            if (clearance(w, p) >= clear and all(math.dist(p, (o['x'], o['y'])) >= apart for j, o in enumerate(w['boxes']) if j != i)
                    and (t is None or math.dist(p, t) >= tower) and all(math.dist(p, q) >= 0.6 for q in robots)):
                was = b['x'], b['y']
                b['x'], b['y'] = round(p[0], 4), round(p[1], 4)
                if not check(w):
                    moved.append(i)
                    break
                b['x'], b['y'] = was
        else:
            raise RuntimeError(f'world {seed}: no spot {clear} m clear for box {i}')
    return moved


def tower_clear(w, seed, clear=1.0, tries=4000):
    """The tower's rule (the user's, 2026-10-15): it stands `clear` or more from walls and furniture, so that the lines
    of boxes laid round it (within 0.5 m) have room for every delivery (one 0.6-0.9 m off a wall left 95-110 deg of
    bearings, five boxes need 125-155). A tower nearer is moved to a random spot that is not, 0.6 m from every robot
    and off every footprint (check), drawn from its own stream (seed, 6). Boxes are then to be cleared of it
    (boxes_clear near_tower). Whether it moved."""
    t = w['tower']
    if clearance(w, (t['x'], t['y'])) >= clear:
        return False
    g = np.random.default_rng([int(seed), 6])
    sx, sy = w['arena']['size']
    robots = [(r['x'], r['y']) for r in (w.get('robots') or {}).values()]
    was = t['x'], t['y']
    for _ in range(tries):
        p = (float(g.uniform(-sx / 2 + clear, sx / 2 - clear)), float(g.uniform(-sy / 2 + clear, sy / 2 - clear)))
        if clearance(w, p) >= clear and all(math.dist(p, q) >= 0.6 for q in robots):
            t['x'], t['y'] = round(p[0], 4), round(p[1], 4)
            if not check(w):
                return True
            t['x'], t['y'] = was
    raise RuntimeError(f'world {seed}: no spot {clear} m clear for the tower')


def check(w):
    """Every footprint inside the arena and apart; returns the list of problems (empty = fine)."""
    sx, sy = w['arena']['size']
    pts = [(r['x'], r['y'], 0.16) for r in (w.get('robots') or {}).values()] + [(b['x'], b['y'], 0.05) for b in w['boxes']]
    pts += [(w['tower']['x'], w['tower']['y'], 0.04)] + [(o['x'], o['y'], {'chair': 0.25, 'table': 0.62}.get(o['kind'], 0.17)) for o in w['obstacles']]
    bad = [f'outside: {p}' for p in pts if abs(p[0]) > sx / 2 - p[2] or abs(p[1]) > sy / 2 - p[2]]
    robots = len(w.get('robots') or {})
    for i, a in enumerate(pts):
        for j, b in enumerate(pts[:i]):
            if not (i < robots and j < robots) and math.hypot(a[0] - b[0], a[1] - b[1]) < a[2] + b[2]:
                bad.append(f'overlap: {a} {b}')
    return bad


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--boxes', type=int, default=None)
    ap.add_argument('--robots', type=int, default=3, choices=(0, 2, 3))
    ap.add_argument('--lying', type=float, default=0.0)
    ap.add_argument('--out', default='-')
    ap.add_argument('--selftest', action='store_true', help='generate 500 worlds and check them')
    a = ap.parse_args()
    if a.selftest:
        import mascot_sim
        assert PALETTE == mascot_sim.PALETTE and TOWER_SIZE == mascot_sim.TOWER_SIZE, 'palette / tower size differ from mascot_sim'
        for s in range(500):
            w = generate(s, lying=0.3)
            assert not check(w), (s, check(w)[:3])
            assert 3 <= w['arena']['size'][0] <= 6 and len(w['robots']) == 3 and 2 <= len(w['boxes']) <= 6, s
            assert generate(s, lying=0.3) == w, 'not reproducible'
        print('500 worlds ok')
        sys.exit()
    text = yaml.safe_dump(generate(a.seed, a.boxes, a.robots, a.lying), sort_keys=False)
    sys.stdout.write(text) if a.out == '-' else open(a.out, 'w').write(text)
