"""Labelled camera images for testing the detectors, from random worlds (worldgen.py).

boxes: one robot stands at a random spot, turned towards a box, the tower or a piece of clutter (0.2-3 m away,
       up to 30 deg off its axis), as the camera delivers the image (S.camera_model: that world's blur, gain, white
       balance, noise; the camera may sit a little off its CAD mount). Labels: every box, the tower and the clutter
       with its class, visible pixels and image box (from segmentation), and its floor position and heading in the
       robot's frame (x forward, y left, from the axle middle).
dock:  a follower behind its leader (HEAD->CHEST or CHEST->ABDOMEN), 0-300 mm back, up to 20 mm and 10 deg off the
       axis, hook open or closed. Labels: the leader's pose in the follower's frame and whether its tag is in view.

    python simulation/source/perception_data.py boxes --worlds 0:200 --per-world 10 --out ~/mascot_data/boxes
    python simulation/source/perception_data.py dock --worlds 0:100 --per-world 12 --out ~/mascot_data/dock

Writes <out>/<scene>_<world>_<k>.png and <out>/labels.jsonl (one line per image). Keep data sets out of git.
"""
import argparse, json, math, multiprocessing as mp, sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
W, H = 1280, 960


def put(m, d, mod, x, y, heading):
    """Place a module so its base_link (axle middle) is at x, y facing heading (rad)."""
    import mascot_sim as S
    yaw = heading - math.pi
    j = m.jnt_qposadr[m.joint(f'{mod}_free').id]
    d.qpos[j:j + 3] = x - math.cos(yaw) * S.AXLE_X, y - math.sin(yaw) * S.AXLE_X, 0.0005
    d.qpos[j + 3:j + 7] = math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)
    d.qvel[m.jnt_dofadr[m.joint(f'{mod}_free').id]:][:6] = 0


def base_pose(m, d, mod):
    """True base_link x, y, heading (rad), pitch (deg, + nose down) of a module."""
    import mascot_sim as S
    b = m.body(mod).id
    R = d.xmat[b].reshape(3, 3)
    p = d.xpos[b] + R @ np.array([S.AXLE_X, 0, 0])
    fwd = -R[:, 0]
    return p[0], p[1], math.atan2(fwd[1], fwd[0]), math.degrees(math.asin(-fwd[2]))


def in_robot(pose, x, y, yaw=None):
    """World floor point (and yaw) -> the robot's frame (x forward, y left)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = x - pose[0], y - pose[1]
    out = [round(c * dx + s * dy, 4), round(-s * dx + c * dy, 4)]
    return out + ([round(math.degrees((yaw - pose[2] + math.pi) % (2 * math.pi) - math.pi), 2)] if yaw is not None else [])


def seg_boxes(seg, ids):
    """Visible pixels and image box [x0, y0, x1, y1] of the geoms in ids. A 3x3 opening drops the single pixels
    that leak through where a face meets the floor exactly (a hidden object shows along the silhouette)."""
    import cv2
    mask = np.isin(seg[:, :, 0], list(ids)) & (seg[:, :, 1] == 5)            # 5 = mjOBJ_GEOM
    mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)).astype(bool)
    if not mask.any():
        return 0, None
    ys, xs = np.nonzero(mask)
    return int(mask.sum()), [int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())]


def quad_px(m, d, g, cam):
    """Pixels the face of a thin box geom (a tag) would cover if nothing hid it: its corners through the true camera."""
    import cv2
    c = m.camera(cam).id
    f = (H / 2) / math.tan(math.radians(m.cam_fovy[c]) / 2)
    R, p, (a, b, _) = d.geom_xmat[g].reshape(3, 3), d.geom_xpos[g], m.geom_size[g]
    corners = [p + R @ np.array([u * a, v * b, 0]) for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    Rc = d.cam_xmat[c].reshape(3, 3)
    q = [(np.asarray(x) - d.cam_xpos[c]) @ Rc for x in corners]              # camera: x right, y up, looking -z
    if any(v[2] >= 0 for v in q):
        return 0
    uv = np.array([[W / 2 + f * v[0] / -v[2], H / 2 - f * v[1] / -v[2]] for v in q], np.float32)
    mask = np.zeros((H, W), np.uint8)
    cv2.fillConvexPoly(mask, np.round(uv).astype(np.int32), 1)
    return int(mask.sum())


def one_world(job):
    scene, seed, per, out, palette = job
    import mujoco, cv2, mascot_sim as S, worldgen as WG
    g = np.random.default_rng(10_000 + seed)
    if scene == 'boxes':
        w = WG.generate(seed, robots=0, lying=0.5, palette=palette)
        w['robots'] = {'head': dict(x=0.0, y=0.0, heading_deg=0.0, camera_error_deg=[round(float(np.clip(g.normal(0, 0.8), -2, 2)), 2) for _ in range(3)])}
        mods = ['HEAD']
    else:
        w = WG.generate(seed, robots=0, n_boxes=2, clutter=0.5, palette=palette, keep_clear=[(0, 0, 0.3), (-0.3, 0, 0.35)])
        lead, fol = ('head', 'chest') if g.random() < 0.5 else ('chest', 'abdomen')
        w['robots'] = {lead: dict(x=0.0, y=0.0), fol: dict(x=-0.3, y=0.0, camera_error_deg=[round(float(np.clip(g.normal(0, 0.8), -2, 2)), 2) for _ in range(3)])}
        mods = [lead.upper(), fol.upper()]
    m, d, _ = S.build_world(w)
    dr = S.Driver(m, d)
    ren = mujoco.Renderer(m, H, W)
    fy = (H / 2) / math.tan(math.radians(m.cam_fovy[m.camera(f'{mods[-1]}_camera').id]) / 2)
    geoms = lambda pre: {i for i in range(m.ngeom) if (m.geom(i).name or '').startswith(pre)}
    objs = [(f'box{i}', f'tier{b["tier"]}', b) for i, b in enumerate(w['boxes'])] + [('tower', 'tower', w['tower'])]
    objs += [(f'obs{i}_', 'clutter', o) for i, o in enumerate(w['obstacles'])]
    sx, sy = w['arena']['size']
    rows = []
    for k in range(per):
        for mod in mods:
            for part in ('gate', 'hook'):
                if f'{mod}_{part}' in [m.actuator(i).name for i in range(m.nu)]:
                    dr.servo(f'{mod}_{part}', 0)
        if scene == 'boxes':
            target, _, o = objs[g.integers(len(objs))]
            for _ in range(200):                                   # a free spot 0.2-3 m from the target, facing near it
                dist, ang = g.uniform(0.2, 3.0), g.uniform(-math.pi, math.pi)
                x, y = o['x'] + dist * math.cos(ang), o['y'] + dist * math.sin(ang)
                clear = all(math.hypot(x - b['x'], y - b['y']) > 0.25 for b in w['boxes'] + [w['tower']] + w['obstacles'])
                if abs(x) < sx / 2 - 0.25 and abs(y) < sy / 2 - 0.25 and clear:
                    break
            heading = ang + math.pi + math.radians(g.uniform(-30, 30))
            put(m, d, 'HEAD', x, y, heading)
        else:
            gap, dy, dyaw = g.uniform(0.0, 0.30), g.uniform(-0.02, 0.02), math.radians(g.uniform(-10, 10))
            hook = 0 if g.random() < 0.5 else -75
            ld, fl = mods
            dr.servo(f'{ld}_hook', hook)
            put(m, d, ld, 0.0, 0.0, 0.0)
            put(m, d, fl, -0.150 - gap + dy * math.sin(dyaw), dy, dyaw)
        mujoco.mj_forward(m, d)
        dr.run(0.35)                                               # settle onto the skids (0.82 deg nose down)
        cam = f'{mods[-1]}_camera'
        ren.update_scene(d, camera=cam)
        img = S.camera_model(ren.render(), g, w['sensors']['camera'])
        ren.enable_segmentation_rendering()
        ren.update_scene(d, camera=cam)
        seg = ren.render()
        ren.disable_segmentation_rendering()
        pose = base_pose(m, d, mods[-1])
        f = f'{scene}_{seed}_{k}.png'
        cv2.imwrite(str(Path(out) / f), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
        row = dict(image=f, scene=scene, world=seed, fy=round(fy, 3), cx=W / 2, cy=H / 2,
                   robot=dict(x=round(pose[0], 4), y=round(pose[1], 4), heading_deg=round(math.degrees(pose[2]), 2), pitch_deg=round(pose[3], 3)),
                   camera_error_deg=w['robots'][mods[-1].lower()]['camera_error_deg'], camera_model=w['sensors']['camera'])
        if scene == 'boxes':
            row['objects'] = []
            lab = np.zeros((H, W), np.uint8)                       # per-pixel label: 1 + index into objects, 0 = other
            for j, (name, cls, o) in enumerate(objs):
                px, bb = seg_boxes(seg, geoms(name))
                if px:
                    lab[np.isin(seg[:, :, 0], list(geoms(name))) & (seg[:, :, 1] == 5)] = j + 1
                item = dict(name=name, cls=cls, px=px, bbox=bb, floor=in_robot(pose, o['x'], o['y'], math.radians(o.get('heading_deg', 0.0))))
                if cls.startswith('tier'):
                    bid = m.body(name).id                               # the box may have settled: take its true pose
                    R = d.xmat[bid].reshape(3, 3)
                    ax = R[:, 0] if not o.get('upright') else R[:, 2]
                    item.update(upright=bool(abs(ax[2]) > 0.7), floor=in_robot(pose, d.xpos[bid][0], d.xpos[bid][1], math.atan2(R[1, 0], R[0, 0])))
                if cls == 'clutter':
                    item['rgba'] = o['rgba']
                row['objects'].append(item)
            row['target'] = target
            row['labels'] = f.replace('.png', '_seg.png')
            cv2.imwrite(str(Path(out) / row['labels']), lab)
        else:
            lp = base_pose(m, d, mods[0])
            px, bb = seg_boxes(seg, {i for i in range(m.ngeom) if m.geom_bodyid[i] == m.body(mods[0]).id and m.geom_matid[i] >= 0
                                     and m.material(m.geom_matid[i]).name.startswith('tag')})
            tg = next(i for i in range(m.ngeom) if m.geom_bodyid[i] == m.body(mods[0]).id and m.geom_matid[i] >= 0
                      and m.material(m.geom_matid[i]).name.startswith('tag'))
            row.update(leader=mods[0], follower=mods[1], hook_cmd_deg=hook, tag_px=px, tag_bbox=bb, tag_px_full=quad_px(m, d, tg, cam),
                       leader_in_follower=in_robot(pose, lp[0], lp[1], lp[2]),
                       gap_mm=round((math.hypot(lp[0] - pose[0], lp[1] - pose[1]) - 0.150) * 1000, 2))
        rows.append(row)
    return rows


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('scene', choices=('boxes', 'dock'))
    ap.add_argument('--worlds', default='0:20')
    ap.add_argument('--per-world', type=int, default=10)
    ap.add_argument('--workers', type=int, default=8)
    ap.add_argument('--out', required=True)
    ap.add_argument('--palette', default='{}', help='JSON: tier1..3 / tower rgba, e.g. {"tier1": [0.8, 0.1, 0.1, 1]}')
    a = ap.parse_args()
    out = Path(a.out).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    lo, hi = (int(x) for x in a.worlds.split(':'))
    n = 0
    with open(out / 'labels.jsonl', 'a') as f, mp.get_context('spawn').Pool(a.workers) as pool:
        for rows in pool.imap_unordered(one_world, [(a.scene, s, a.per_world, str(out), json.loads(a.palette)) for s in range(lo, hi)]):
            for r in rows:
                f.write(json.dumps(r) + '\n')
            n += len(rows)
            print(f'{n} images', end='\r', flush=True)
    print(f'{n} images in {out}')
