"""MASCOT explainer videos (12-15): one short MuJoCo video per scene, each understandable on its own.

A scene re-renders a recorded trial (the sim_bridge state log, 60 Hz for skills) with a close perspective camera, labels
on the robots, their parts and the objects (what each is and what it is for), a title, step captions that follow what
the skill did (its logged phases and the physical events read from the log: hook and gate angles, gaps, box positions),
and where it helps a picture-in-picture inset (a robot's own camera). All text is English. No physics is run.

Colours: each module its own light tint (H blue-grey, C sand, A light grey); purple marks the part the skill moves (the
hook when docking, the gates when loading and unloading); boxes red / yellow / blue by tier; the goal tower green.

Usage (repo root; conda env mascot; CPU rendering, the GPU is not needed):
  python research/video_1215/scene_video.py SCENE [--seed S] [--png T OUT.png ...] [--out OUT.mp4]
  SCENE: a key of SCENES; its trial is runs/video_1215/skills/<trial>/ (vtrials.py), the lowest passed seed by default.
  --png T OUT: only that frame (T: sim time in s, or i<N> for video frame N).
Output: 1920 x 1080, 30 fps, H.264 (crf 18), default research/video_1215/out/<NN>_<scene>.mp4 (git-ignored).
"""
import argparse
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / 'research/v2_20261123/v3/mj'))
import mj_video as MV  # noqa: E402  (sets MUJOCO_GL=osmesa; puts mj_frame, mascot_sim, mascot_mission on the path)
import mj_frame as F  # noqa: E402

W, H, FPS, STRIP = 1920, 1080, 30, 150
RUNS = ROOT / 'runs/video_1215/skills'
NAME = {'head': 'H', 'chest': 'C', 'abdomen': 'A'}
FULL = {'head': 'H (head module)', 'chest': 'C (chest module)', 'abdomen': 'A (abdomen module)'}
TINT = {'HEAD': (0.72, 0.78, 0.86), 'CHEST': (0.87, 0.81, 0.67), 'ABDOMEN': (0.80, 0.80, 0.80)}
ACCENT, NEUTRAL = (0.58, 0.18, 0.82), (0.36, 0.36, 0.40)
INK, SLATE = (20, 20, 24), (46, 52, 64)
TIER_TXT = {1: 'Tier 1 box (11 cm)', 2: 'Tier 2 box (21.5 cm)', 3: 'Tier 3 box (32 cm)'}
font = MV.font


def base(r):
    """The module's kind: head2 -> head (sets 2 and 3 name their modules head2, chest3, ...)."""
    return r.rstrip('23')


def tag(r, sets=1):
    """A module's short name: H, C, A with one set; H1, C2, ... with more."""
    return NAME[base(r)] + ((r[len(base(r)):] or '1') if sets > 1 else '')


# ------------------------------------------------------------------------------------------------- a recorded trial
class Clip:
    """A trial's state log in its own model: poses, joints and named points at any time."""

    def __init__(self, prefix, accent=()):
        import mujoco
        self.mj = mujoco
        self.h, rows = F.load(prefix)
        self.m, self.d = F.model(self.h['world'], W, H, fig1=True)
        self.m.vis.quality.shadowsize, self.m.vis.quality.offsamples = 4096, 8
        assert self.m.nq == self.h['nq'], 'the model is not the world the log was recorded in'
        self.t, self.q, self.w = rows[:, 0].astype(np.float64), rows[:, 1:], self.h['world']
        adr = {self.m.body(self.m.jnt_bodyid[j]).name: int(self.m.jnt_qposadr[j]) for j in range(self.m.njnt)
               if self.m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE}
        self.robots = [f'{r}{s}' for s in ('', '2', '3') for r in ('head', 'chest', 'abdomen') if f'{r}{s}' in self.w['robots']]
        self.org = {}                                # each module's origin (N, 2) and yaw (N,); it faces -x of it
        for r in self.robots:
            a = self.q[:, adr[r.upper()]:adr[r.upper()] + 7].astype(np.float64)
            qw, qx, qy, qz = a[:, 3], a[:, 4], a[:, 5], a[:, 6]
            self.org[r] = (a[:, :2], np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))
        nb = len(self.w.get('boxes', []))
        self.bq = np.stack([self.q[:, adr[f'box{i}']:adr[f'box{i}'] + 7] for i in range(nb)], 1) if nb else np.zeros((len(self.t), 0, 7))
        self.paint(accent)
        self.r = mujoco.Renderer(self.m, H, W)
        self.ring = None                                 # ((x, y), radius): a dashed green circle on the floor
        self.shadow_follow = False                       # the shadow map around the camera's look-at point
        self.opt = mujoco.MjvOption()
        self.opt.geomgroup[:] = (1, 1, 1, 0, 0, 0)
        self._i = None

    def paint(self, accent):
        """Module bodies in their tints; the hooks and gates named in accent ('hook', 'gate') purple, the others grey."""
        m = self.m
        self.body_geoms = []                         # the modules' bodies (see-through on demand: alpha)
        for g in range(m.ngeom):
            root, body = m.body(m.body_rootid[m.geom_bodyid[g]]).name, m.body(m.geom_bodyid[g]).name
            if root.rstrip('23') not in TINT or m.geom_group[g] != 1:
                continue
            part = body[len(root) + 1:]
            if part in ('hook', 'gate'):
                m.geom_rgba[g][:3] = ACCENT if part in accent or body in accent else NEUTRAL
            elif body == root:
                if np.allclose(m.geom_rgba[g][:3], (0.62, 0.70, 0.78), atol=0.01):
                    m.geom_rgba[g][:3] = TINT[root.rstrip('23')]
                self.body_geoms.append(g)

    def follow_shadows(self, half=5.0):
        """Shadows from a map +-half m around the camera's look-at point, not over the whole arena: a big arena's map is
        too coarse and bands the floor with dotted lines."""
        self.m.vis.map.shadowclip = half / self.m.stat.extent
        self.r.close()
        self.r = self.mj.Renderer(self.m, H, W)
        self.shadow_follow = True

    def alpha(self, a):
        self.m.geom_rgba[self.body_geoms, 3] = a

    def see_through_furniture(self, a=0.3):
        """Table tops and chair seats see-through: a robot under them stays in sight from above."""
        for g in range(self.m.ngeom):
            if self.m.geom(g).name.startswith('obs') and self.m.geom(g).name.endswith(('_seat', '_top')):
                self.m.geom_rgba[g][3] = a

    def index(self, t):
        return int(np.clip(np.searchsorted(self.t, t), 0, len(self.t) - 1))

    def at(self, t):
        i = self.index(t)
        if i != self._i:
            self.d.qpos[:] = self.q[i]
            self.mj.mj_forward(self.m, self.d)
            self._i = i
        return i

    def render(self, cam, dots=()):
        """The picture from a free camera; dots: world points drawn as small red spheres in the scene (hidden behind
        what stands in front of them)."""
        c = self.mj.MjvCamera()
        c.lookat[:] = cam[:3]
        c.distance, c.azimuth, c.elevation = cam[3:]
        self.r.update_scene(self.d, c, self.opt)
        scn = self.r.scene
        if self.shadow_follow:
            for j in range(scn.nlight):
                if scn.lights[j].castshadow:
                    scn.lights[j].pos[:] = np.asarray(cam[:3]) - np.asarray(scn.lights[j].dir) * 6.0
        for p in dots:
            if scn.ngeom >= scn.maxgeom:
                break
            self.mj.mjv_initGeom(scn.geoms[scn.ngeom], self.mj.mjtGeom.mjGEOM_SPHERE, np.array([0.011, 0, 0]), np.asarray(p, float),
                                 np.eye(3).ravel(), np.array([0.90, 0.10, 0.10, 1.0], np.float32))
            scn.ngeom += 1
        if self.ring:
            (x, y), rad = self.ring
            for k in range(72):
                if scn.ngeom >= scn.maxgeom:
                    break
                a = 2 * math.pi * k / 72
                R = np.array([[-math.sin(a), -math.cos(a), 0.0], [math.cos(a), -math.sin(a), 0.0], [0.0, 0.0, 1.0]])
                self.mj.mjv_initGeom(scn.geoms[scn.ngeom], self.mj.mjtGeom.mjGEOM_BOX, np.array([math.pi * rad / 72 * 0.55, 0.009, 0.0015]),
                                     np.array([x + rad * math.cos(a), y + rad * math.sin(a), 0.002]), R.ravel(),
                                     np.array([0.10, 0.62, 0.25, 1.0], np.float32))
                scn.ngeom += 1
        return self.r.render()

    def joint(self, name):
        """The joint's position over the whole log (rad or m)."""
        return self.q[:, self.m.jnt_qposadr[self.m.joint(name).id]].astype(float)

    def point(self, body, local):
        """A point given in a body's own frame (module frame: x backwards, y left, z up), in the world now."""
        b = self.m.body(body).id
        return self.d.xpos[b] + self.d.xmat[b].reshape(3, 3) @ np.asarray(local, float)

    def corners(self, r):
        """A module's bounding box corners in the world now."""
        return [self.point(r.upper(), (x, y, z)) for x in (-0.01, 0.17) for y in (-0.105, 0.105) for z in (0.0, 0.13)]

    def yaw(self, r, t):
        """The module frame's yaw at t (the robot faces -x of it)."""
        return float(self.org[r][1][self.index(t)])

    def gap(self, lead, fol):
        """The follower's origin behind the leader's, along the leader's axis, minus the pitch (m; 0 = docked)."""
        import mascot_sim as S
        (pa, ya), (pb, _) = self.org[lead], self.org[fol]
        dv = pb - pa
        return np.cos(ya) * dv[:, 0] + np.sin(ya) * dv[:, 1] - S.PITCH

    def first(self, cond, after=-math.inf):
        """The first log time at or after `after` where cond (a bool array over the log) holds; None if never."""
        idx = np.flatnonzero(cond & (self.t >= after))
        return float(self.t[idx[0]]) if len(idx) else None

    def cam_px(self, cam, P, w, h):
        """World points -> pixels of a robot's camera (by name), rendered at w x h."""
        k = self.m.camera(cam).id
        v = (np.atleast_2d(np.asarray(P, float)) - self.d.cam_xpos[k]) @ self.d.cam_xmat[k].reshape(3, 3)
        f = (h / 2) / math.tan(math.radians(self.m.cam_fovy[k]) / 2)
        return np.stack([w / 2 + f * v[:, 0] / -v[:, 2], h / 2 - f * v[:, 1] / -v[:, 2]], 1)


def project(P, cam, w=W, h=H, fovy=30.0):
    return MV.project(P, cam, w, h, fovy)


def fit(points, az, el, box, fovy=30.0, dist=None):
    """A free camera at azimuth az, elevation el (deg) that shows every point inside box (px), as large as fits (or at
    the given distance), centred."""
    P = np.asarray(points, float)
    cam = [*((P.min(0) + P.max(0)) / 2), dist or 2.0, az, el]
    a = math.radians(az)
    right, fwd = np.array([math.sin(a), -math.cos(a), 0.0]), np.array([math.cos(a), math.sin(a), 0.0])
    for _ in range(8):
        if dist is None:
            lo, hi = 0.2, 30.0
            for _ in range(40):
                cam[3] = (lo + hi) / 2
                p = project(P, cam, fovy=fovy)
                ok = p[:, 0].min() >= box[0] and p[:, 0].max() <= box[2] and p[:, 1].min() >= box[1] and p[:, 1].max() <= box[3]
                lo, hi = (lo, cam[3]) if ok else (cam[3], hi)
            cam[3] = hi
        p = project(P, cam, fovy=fovy)
        err = np.array([(p[:, 0].min() + p[:, 0].max() - box[0] - box[2]) / 2, (p[:, 1].min() + p[:, 1].max() - box[1] - box[3]) / 2])
        e = np.array(cam[:3])                         # move the look-at point on the ground by the pixel error
        q = project(np.array([e, e + 0.01 * right, e + 0.01 * fwd]), cam, fovy=fovy)
        step = 0.01 * np.linalg.solve(np.array([q[1] - q[0], q[2] - q[0]]).T, err)
        cam[:3] = list(e + step[0] * right + step[1] * fwd)
    return tuple(float(x) for x in cam)


# ------------------------------------------------------------------------------------------------- drawing
def chip_size(text, style, size=26):
    f = font(size, style in ('module', 'tower', 'accent'))
    sw = 26 if style.startswith('box') or style == 'tower' else 0
    return f.getbbox(text)[2] + 26 + sw, size + 18


def chip(dr, ats, centre, text, style='part', size=26):
    """A label centred at `centre` (px) with a leader line to each of its anchors `ats` (px).
    style: module, part, accent, box<k>, tower."""
    f = font(size, style in ('module', 'tower', 'accent'))
    sw = 26 if style.startswith('box') or style == 'tower' else 0
    w, h = chip_size(text, style, size)
    cx, cy = centre
    x0, y0 = cx - w / 2, cy - h / 2
    for at in ats:
        dr.line([tuple(at), (cx, cy)], fill=(30, 30, 34, 230), width=3)
        dr.ellipse((at[0] - 6, at[1] - 6, at[0] + 6, at[1] + 6), fill=(30, 30, 34, 240), outline=(255, 255, 255, 255), width=2)
    fill, ink, edge = {'module': ((*SLATE, 242), (255, 255, 255, 255), None),
                       'accent': ((*(int(255 * x) for x in ACCENT), 245), (255, 255, 255, 255), None),
                       'tower': ((255, 255, 255, 245), (*INK, 255), (*MV.GREEN, 255))}.get(
        style, ((255, 255, 255, 240), (*INK, 255), (90, 90, 96, 255)))
    dr.rounded_rectangle((x0, y0, x0 + w, y0 + h), radius=9, fill=fill, outline=edge, width=3 if edge else 0)
    x = x0 + 13
    if sw:
        col = MV.GREEN if style == 'tower' else MV.TIER[int(style[3:])]
        dr.rounded_rectangle((x, cy - 9, x + 18, cy + 9), radius=3, fill=(*col, 255))
        x += sw
    dr.text((x, cy), text, font=f, fill=ink, anchor='lm')


def _rot(v, deg):
    a = math.radians(deg)
    return np.array([v[0] * math.cos(a) - v[1] * math.sin(a), v[0] * math.sin(a) + v[1] * math.cos(a)])


TURNS = (0, 25, -25, 50, -50, 80, -80, 115, -115, 150, -150, 180)


def seg_marks(a, b, r=14, step=18):
    """Small squares along the segment a-b (px), for labels to keep off a drawn arrow."""
    n = max(1, int(np.hypot(*(np.asarray(b) - a)) // step))
    return [(x - r, y - r, x + r, y + r) for x, y in np.linspace(a, b, n + 1)]


def place(labels, keep, avoid):
    """Label centres, in order of importance: each takes its wished offset turned by the first of TURNS (and up to
    1.6x longer) that overlaps no label placed before, no area in `avoid` and stays in the picture; last frame's
    choice first while it is still free (no jumping). labels: (anchors px (n, 2), text, style, offset); keep: {text:
    (turn, scale)}, updated. Returns [(anchors, centre, text, style)]."""
    done, out = [], []
    pins = [(j, (a[0] - 16, a[1] - 16, a[0] + 16, a[1] + 16)) for j, lab in enumerate(labels) for a in lab[0]]

    def rect(c, w, h):
        return (c[0] - w / 2 - 6, c[1] - h / 2 - 6, c[0] + w / 2 + 6, c[1] + h / 2 + 6)

    def bad(r, j):                                       # overlaps: chips placed, areas to avoid, the others' anchors
        inside = r[0] >= 0 and r[1] >= 0 and r[2] <= W and r[3] <= H - STRIP
        return sum(MV._overlap(r, q) for q in done + list(avoid) + [p for i, p in pins if i != j]) + (0 if inside else 1e6)
    for j, (ats, text, style, off) in enumerate(labels):
        w, h = chip_size(text, style)
        base = ats.mean(0)
        cands = [(t, k) for k in (1.0, 1.3, 1.6) for t in TURNS]
        if text in keep:
            cands.insert(0, keep[text])
        best = None
        for t, k in cands:
            c = base + _rot(np.asarray(off, float) * k, t)
            cost = bad(rect(c, w, h), j)
            if best is None or cost < best[0]:
                best = (cost, c, (t, k))
            if cost == 0:
                break
        keep[text] = best[2]
        done.append(rect(best[1], w, h))
        out.append((ats, best[1], text, style))
    return out


def panel(dr, box, fill=(24, 26, 32, 228)):
    dr.rounded_rectangle(box, radius=14, fill=fill)


def wrap_text(text, f, width):
    lines, cur = [], ''
    for w_ in text.split():
        nxt = (cur + ' ' + w_).strip()
        if f.getbbox(nxt)[2] <= width or not cur:
            cur = nxt
        else:
            lines.append(cur)
            cur = w_
    return lines + ([cur] if cur else [])


def intro_hold(intro, legend):
    """How long the first frame stays, so that a first-time viewer can read the intro and the legend: 4 words a
    second, 6 to 18 s."""
    return float(np.clip(len(' '.join(list(intro) + list(legend)).split()) / 4.0, 6.0, 18.0))


class Scene:
    """A scene video: a fixed camera on a Clip from t0 to t1, its steps [(t, caption, detail)], labels(t) ->
    [(anchor xyz, text, style, offset px)], an optional inset (a robot camera) and an optional draw(scene, dr, t)."""

    def __init__(self, clip, title, intro, legend, t0, t1, cam, steps, labels, speed=1.0, inset=None, draw=None, see=None,
                 segs=None, mini=None, dots=None):
        self.c, self.title, self.intro, self.legend, self.t0, self.t1, self.cam = clip, title, intro, legend, t0, t1, cam
        self.steps, self.labels, self.speed, self.inset, self.draw, self.see = steps, labels, speed, inset, draw, see
        self.segs = segs or [(t0, t1, speed)]             # (from, to, speed): the run's parts, one after the other
        self.mini = mini                                  # dict(robots=..., at=..., size=...): a top view of the arena
        self.dots = dots                                  # dots(t): world points drawn as red dots (lidar beam ends)
        self.number, self.hold1 = '', 3.0               # video s: the last frame at the end
        self.hold0 = intro_hold(intro, legend)            # video s: the first frame, under the intro and the legend
        self.keep = {}                                    # each label's last placement
        self.zero = steps[0][0] if steps else t0
        if inset:
            import mujoco
            self.ir = mujoco.Renderer(clip.m, inset['size'][1], inset['size'][0])

    def times(self):
        """Sim time of every video frame: the intro hold, the run at self.speed, the end hold."""
        run = np.concatenate([np.arange(a, b, v / FPS) for a, b, v in self.segs] + [[self.t1]])
        return np.concatenate([np.full(int(self.hold0 * FPS), self.t0), run, np.full(int(self.hold1 * FPS), self.t1)])

    def frame(self, t, n):
        from PIL import Image, ImageDraw
        c = self.c
        c.at(t)
        c.alpha(self.see(t) if self.see else 1.0)
        cam = self.cam(t) if callable(self.cam) else self.cam
        img = Image.fromarray(c.render(cam, self.dots(t) if self.dots else ())).convert('RGBA')
        ov = Image.new('RGBA', img.size, (0, 0, 0, 0))
        dr = ImageDraw.Draw(ov)
        self.marks = []                                   # areas the overlay drew on (arrows): labels keep off them
        if self.draw:
            self.draw(self, dr, t, cam)
        intro = n < self.hold0 * FPS
        inset = self.inset and t < self.inset.get('until', math.inf)
        head = self._header_box(intro)[0]                 # the title (and the intro under it)
        avoid = [head] + self.marks
        panels = [head]                                   # the title, the inset and the minimap cover the picture
        for box in [b for b in (self.inset if inset else None, self.mini if not intro else None) if b]:
            (x, y), (w, h) = box['at'], box['size']
            panels.append((x - 10, y - 56, x + w + 10, y + h + 10))
        avoid += panels
        labs = [(project(np.atleast_2d(lab[0]), cam), *lab[1:]) for lab in self.labels(t)]   # (anchor(s), text, style, offset)
        seen = lambda a: ((a[:, 0] > 40) & (a[:, 0] < W - 40) & (a[:, 1] > 120) & (a[:, 1] < H - STRIP - 20)   # noqa: E731
                          & ~np.any([(a[:, 0] > p[0]) & (a[:, 0] < p[2]) & (a[:, 1] > p[1]) & (a[:, 1] < p[3]) for p in panels] or [False], 0))
        labs = [lab for lab in labs if seen(lab[0]).any()]   # (what is in the picture, not under a panel)
        for ats, centre, text, style in place(labs, self.keep, avoid):
            chip(dr, ats, centre, text, style)
        self._header(dr, intro)
        self._strip(dr, t, intro)
        img.alpha_composite(ov)
        if inset:
            self._inset(img, t)
        if self.mini and not intro:
            from PIL import Image as _I, ImageDraw as _D
            (x, y), (w, h) = self.mini['at'], self.mini['size']
            img.alpha_composite(_I.new('RGBA', (w + 12, h + 56), (24, 26, 32, 235)), (x - 6, y - 50))
            img.alpha_composite(minimap(c, t, cam, self.mini['robots'], (w, h), ring=self.mini.get('ring', False)), (x, y))
            name, z = next(((n_, z_) for n_ in ('The whole arena, seen from above', 'The whole arena from above')
                            for z_ in (26, 24, 22) if font(z_, True).getbbox(n_)[2] <= w - 8), ('The arena from above', 22))
            _D.Draw(img).text((x + 4, y - 25), name, font=font(z, True), fill=(255, 255, 255, 255), anchor='lm')
        return img.convert('RGB')

    def _inset(self, img, t):
        """A robot's camera view, lit by its own headlight (the scene light does not reach inside the train)."""
        from PIL import Image, ImageDraw
        c, ins = self.c, self.inset
        (x, y), (w, h) = ins['at'], ins['size']
        hl = c.m.vis.headlight
        keep = hl.ambient.copy(), hl.diffuse.copy()
        hl.ambient[:], hl.diffuse[:] = 0.40, 0.55
        cam = c.mj.MjvCamera()
        cam.type, cam.fixedcamid = c.mj.mjtCamera.mjCAMERA_FIXED, c.m.camera(ins['camera']).id
        self.ir.update_scene(c.d, cam, c.opt)
        pic = Image.fromarray(self.ir.render()).convert('RGBA')
        hl.ambient[:], hl.diffuse[:] = keep
        dr = ImageDraw.Draw(pic)
        if ins.get('mark'):
            ins['mark'](self, dr, t, w, h)
        img.alpha_composite(Image.new('RGBA', (w + 12, h + 56), (24, 26, 32, 235)), (x - 6, y - 50))
        img.alpha_composite(pic, (x, y))
        ImageDraw.Draw(img).text((x + 4, y - 25), ins['title'], font=font(26, True), fill=(255, 255, 255, 255), anchor='lm')

    def _header_box(self, intro):
        """The title panel (px), its title and its intro lines."""
        ft, fb = font(42, True), font(28)
        head = f'{self.number}.  {self.title}' if self.number else self.title
        lines = [ln for p in self.intro for ln in wrap_text(p, fb, 1100) + ['']][:-1] if intro else []
        w = max([ft.getbbox(head)[2]] + [fb.getbbox(ln)[2] for ln in lines]) + 60
        h = 80 + sum(40 if ln else 14 for ln in lines) + (16 if lines else 0)
        return (30, 26, 30 + w, 26 + h), head, lines

    def _header(self, dr, intro):
        """Top left: the scene's number and title; under the intro hold also what the scene shows."""
        box, head, lines = self._header_box(intro)
        ft, fb = font(42, True), font(28)
        panel(dr, box)
        dr.text((60, 66), head, font=ft, fill=(255, 255, 255, 255), anchor='lm')
        y = 126
        for ln in lines:
            if ln:
                dr.text((60, y), ln, font=fb, fill=(225, 228, 235, 255), anchor='lm')
            y += 40 if ln else 14

    def _strip(self, dr, t, intro):
        """The bottom strip: the legend under the intro, then 'Step k of n', the step's caption and its detail."""
        dr.rectangle((0, H - STRIP, W, H), fill=(24, 26, 32, 242))
        v = next((v for a, b, v in self.segs if t < b), self.segs[-1][2])
        clock = f'Time {max(0.0, t - self.zero):4.1f} s   ' + ('real speed' if v == 1 else f'{v:g}x speed')
        dr.text((W - 50, H - STRIP + 40), clock, font=font(26), fill=(170, 175, 186, 255), anchor='rm')
        if intro:
            for j, ln in enumerate(self.legend[:2]):
                dr.text((60, H - STRIP + 40 + 50 * j), ln, font=font(28), fill=(215, 218, 226, 255), anchor='lm')
            return
        k = max((i for i, s in enumerate(self.steps) if s[0] <= t + 1e-9), default=None)
        if k is None:
            return
        _, main, detail = self.steps[k]
        dr.text((60, H - STRIP + 40), f'Step {k + 1} of {len(self.steps)}', font=font(26), fill=(150, 200, 255, 255), anchor='lm')
        room = W - 250 - 400                           # left of the clock
        size = next((z for z in (34, 32, 30, 28) if font(z, True).getbbox(main)[2] <= room), 28)
        assert font(size, True).getbbox(main)[2] <= room + 60, f'caption too long: {main}'
        dr.text((250, H - STRIP + 40), main, font=font(size, True), fill=(255, 255, 255, 255), anchor='lm')
        for j, ln in enumerate(wrap_text(detail, font(27), W - 320)[:2]):
            dr.text((250, H - STRIP + 88 + 36 * j), ln, font=font(27), fill=(215, 218, 226, 255), anchor='lm')


# ------------------------------------------------------------------------------------------------- the scenes
MAIN = (70, 280, W - 70, H - STRIP - 40)             # where the robots go (px): below the title, above the strip
BESIDE = (70, 280, W - 620, H - STRIP - 40)          # the same, left of a top-right inset
INSET = dict(at=(W - 30 - 560, 110), size=(560, 420))
SMALL = dict(at=(W - 30 - 480, 110), size=(480, 360))       # an inset above a wide scene
BAND = (70, 520, W - 70, H - STRIP - 40)                    # a wide scene's band below a SMALL inset
TRAIN = ('head', 'chest', 'abdomen')


def members(c):
    """The trial's robots, front first."""
    return [r for r in TRAIN if r in c.robots]


def box_pts(c, b):
    """A box's eight corners in the world now."""
    g = next(g for g in range(c.m.ngeom) if c.m.geom_bodyid[g] == c.m.body(f'box{b}').id)
    R, sz = c.d.geom_xmat[g].reshape(3, 3), c.m.geom_size[g]
    return [c.d.geom_xpos[g] + R @ (x * sz[0], y * sz[1], z * sz[2]) for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]


def view(c, robots, t0, t1, rel=90.0, el=-40.0, box=MAIN, boxes=(), extra=()):
    """A camera looking `rel` deg left of the train's heading at t0 (90: from its right side, its front to the right of
    the picture; 135: from its front right), fitting every module and the given boxes over [t0, t1]."""
    az = math.degrees(c.yaw(robots[0], t0)) + 180.0 + rel
    pts = list(extra)
    for t in np.linspace(t0, t1, 24):
        c.at(t)
        for r in robots:
            pts += c.corners(r)
        for b in boxes:
            pts += box_pts(c, b)
    return fit(pts, az, el, box)


def track(c, robots, t0, t1, rel=90.0, el=-40.0, box=MAIN, boxes=(), extra=(), smooth=3.0, pad=0.0, zoom=False, dmin=0.0):
    """A camera at a fixed angle (as view) and a fixed distance that keeps the modules (with `pad` m of floor around
    each) and the given boxes in the picture while it pans after them (each moment's best centre, smoothed over
    `smooth` s). zoom: the distance follows the modules' spread instead (the running maximum over `smooth` s,
    smoothed: everything stays in). Returns cam(t)."""
    who = robots if callable(robots) else (lambda t: robots)   # (robots(t): the modules to keep in at each time)
    az = math.degrees(c.yaw(who(t0)[0], t0)) + 180.0 + rel
    ts = np.linspace(t0, t1, max(24, int((t1 - t0) * 2)))
    sets = []
    for t in ts:
        c.at(t)
        pts = list(extra(t) if callable(extra) else extra)   # (extra(t): points to keep in at each time)
        for r in who(t):
            pts += c.corners(r)
            if pad:
                m_ = c.point(r.upper(), (0.075, 0.0, 0.0))
                pts += [m_ + (dx, dy, 0.0) for dx in (-pad, pad) for dy in (-pad, pad)]
        for b in boxes:
            pts += box_pts(c, b)
        sets.append(pts)
    d = np.maximum([fit(P, az, el, box)[3] for P in sets], dmin)
    k = max(1, int(smooth / (ts[1] - ts[0]) / 2))
    if zoom:
        d = np.array([d[max(0, i - k):i + k + 1].max() for i in range(len(d))])
        d = np.convolve(np.pad(d, k, mode='edge'), np.ones(2 * k + 1) / (2 * k + 1), mode='valid')
    else:
        d = np.full(len(ts), d.max())
    look = np.array([fit(P, az, el, box, dist=d[i])[:3] for i, P in enumerate(sets)])
    pad = np.concatenate([np.repeat(look[:1], k, 0), look, np.repeat(look[-1:], k, 0)])
    look = np.array([pad[i:i + 2 * k + 1].mean(0) for i in range(len(ts))])

    def cam(t):
        return (*(np.interp(t, ts, look[:, j]) for j in range(3)), float(np.interp(t, ts, d)), az, el)
    return cam


def side_cam(c, robots, t0, t1, el=-40.0, box=MAIN):
    return view(c, robots, t0, t1, 90.0, el, box)


def mark(dr, p, w, h, txt, colour=(255, 200, 0)):
    """A rectangle around projected points p (px) with a tag under it, in a w x h picture; nothing if out of view."""
    if p[:, 0].max() < 0 or p[:, 0].min() > w or p[:, 1].max() < 0 or p[:, 1].min() > h:
        return
    x0, y0, x1, y1 = max(p[:, 0].min(), 2), max(p[:, 1].min(), 2), min(p[:, 0].max(), w - 3), min(p[:, 1].max(), h - 3)
    dr.rectangle((x0, y0, x1, y1), outline=(*colour, 255), width=4)
    f = font(24, True)
    tw = f.getbbox(txt)[2] + 16
    ty = y1 + 8 if y1 + 44 < h else y0 - 44 if y0 > 48 else y0 + 8
    tx = min(max(4, (x0 + x1) / 2 - tw / 2), w - tw - 4)
    dr.rectangle((tx, ty, tx + tw, ty + 34), fill=(*colour, 255))
    dr.text((tx + 8, ty + 17), txt, font=f, fill=(*INK, 255), anchor='lm')


def tag_mark(lead, fol):
    """The inset's mark: the leader's AprilTag where the follower's camera sees it."""
    import mascot_sim as S

    def f(scene, dr, t, w, h):
        c = scene.c
        g = int(np.flatnonzero(c.m.geom_matid == c.m.material(f'tag{S.TAGS[lead.upper()]}').id)[0])
        R, s = c.d.geom_xmat[g].reshape(3, 3), c.m.geom_size[g]
        P = [c.d.geom_xpos[g] + R @ (a * s[0] * 1.6, b * s[1] * 1.6, 0) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        mark(dr, c.cam_px(f'{fol.upper()}_camera', P, w, h), w, h, f'AprilTag on {NAME[lead]}')
    return f


def box_mark(cam, b, until=math.inf):
    """The inset's mark: box b where the robot camera `cam` sees it (until a time: inside the passage it is hidden)."""
    def f(scene, dr, t, w, h):
        c = scene.c
        if t < until:
            P = np.array(box_pts(c, b))
            if (((P - c.d.cam_xpos[c.m.camera(cam).id]) @ c.d.cam_xmat[c.m.camera(cam).id].reshape(3, 3))[:, 2] < -0.02).all():
                mark(dr, c.cam_px(cam, P, w, h), w, h, TIER_TXT[c.w['boxes'][b]['tier']].split(' (')[0])
    return f


def train_name(rs):
    return '-'.join(NAME[r] for r in rs)


def moving(c, r, after, v_min=0.01, back=False):
    """The first time after `after` the module r drives forward (or backward) faster than v_min (m/s)."""
    p, yaw = c.org[r]
    k = 6
    v = np.zeros(len(c.t))
    v[:-k] = np.einsum('ij,ij->i', p[k:] - p[:-k], -np.stack([np.cos(yaw[:-k]), np.sin(yaw[:-k])], 1)) / np.maximum(c.t[k:] - c.t[:-k], 1e-6)
    return c.first(v < -v_min if back else v > v_min, after)


def scene_dock(c, row, joining=False):
    """Docking. Steps from the log: the leader's hook opens; the follower closes the gap on the tag; contact and
    hook closed; the reseat (the hook opens and closes again while the follower pushes); the pull test (the gap
    opens only the hook's play); docked."""
    v, tr = row['video'], c.w['trial'].get('leader_train', [])
    lead, fol = c.w['trial']['leader'], c.w['trial']['follower']
    L, Fo = NAME[lead], NAME[fol]
    train = train_name([*reversed(tr), lead])
    done = f'{train}-{Fo}'
    ang, gap = np.abs(np.degrees(c.joint(f'{lead.upper()}_hook'))), c.gap(lead, fol)
    t_start, t_end = v['start'], v['skill_end'] or v['trial_end']
    ph = {p[1]: p[0] for p in v['phases']}
    g0 = gap[c.index(t_start)]
    t_open = c.first(ang > 15, t_start)
    t_move = c.first(gap < g0 - 0.003, t_start)
    t_touch = c.first(gap < 0.002, t_move or t_start)
    t_closed = c.first(ang < 3, t_touch) if t_touch else None
    t_reseat = c.first(ang > 15, t_closed) if t_closed else None
    t_pull = ph.get('pull_test')
    if t_reseat and t_pull and t_reseat > t_pull:
        t_reseat = None
    pull_gap = gap[(c.t >= t_pull) & (c.t <= t_end)].max() * 1000 if t_pull else None
    steps = [(t_start, f'{Fo} waits {g0 * 100:.0f} cm behind {train}, roughly in line. The docking skill starts.',
              'Getting this close is the mission\'s job. From here on the skill works on its own, on the robots\' own sensors.')]
    if t_open:
        steps.append((t_open, f'{L} opens its hook (purple) and holds still.',
                      f'The hook is a servo-driven latch at the back of {L}. Open, it lets {Fo} drive in.'))
    if t_move:
        steps.append((t_move, f'{Fo} drives in slowly, steering on the AprilTag inside {L} (inset).',
                      f'{Fo}\'s camera measures where the tag is, so {Fo} knows its distance and offset to {L} and lines up with it.'))
    if t_touch:
        steps.append((t_touch, f'The modules meet: {L}\'s two pins slide into {Fo}\'s two sockets.',
                      f'{Fo} keeps pushing so the pins sit fully home, and {L} closes its hook over {Fo}.'))
    if t_reseat:
        steps.append((t_reseat, f'Reseat: {L} opens its hook fully, {Fo} pushes in again, and {L} closes it.',
                      'A hook resting on the edge of its catch could hold by friction alone. Re-seating drops it fully into the catch.'))
    if t_pull:
        steps.append((t_pull, f'Pull test: {Fo} pulls back at 70 % motor power. The hook holds.',
                      f'The modules part by only {pull_gap:.0f} mm, the hook\'s play. Then {Fo}\'s camera checks that {Fo} sits '
                      f'fully in, and {L}\'s hook sensor checks that the hook is closed.'))
    steps.append((t_end, f'Docked: {done} is one train now.',
                  'Each module still drives its own two wheels. The train runs one shared motion plan, '
                  'and a longer train can carry longer boxes.'))
    t0, t1 = t_start - 0.3, t_end + 1.5
    robots = [*tr, lead, fol]
    cam = side_cam(c, robots, t0, t1, box=BESIDE)
    hook = next(g for g in range(c.m.ngeom) if c.m.geom_bodyid[g] == c.m.body(f'{lead.upper()}_hook').id and c.m.geom_group[g] == 1)

    def labels(t):
        c.at(t)
        out = [(c.point(r.upper(), (0.075, 0.0, 0.125)), FULL[r], 'module', (0, -120)) for r in robots]
        out.append((np.array(c.d.geom_xpos[hook]), f'Hook of {L}', 'accent', (0, -260)))
        if t_touch is None or t < t_touch:             # in the sockets the pins are hidden
            out.append(([c.point(lead.upper(), (0.17, y, 0.043)) for y in (0.058, -0.058)], f'Two pins of {L}', 'part', (60, 250)))
            out.append(([c.point(fol.upper(), (0.0, y, 0.043)) for y in (0.058, -0.058)], f'Two sockets of {Fo}', 'part', (-60, 250)))
        return out
    inset = dict(INSET, camera=f'{fol.upper()}_camera', mark=tag_mark(lead, fol), title=f'What {Fo}\'s camera sees')
    title = f'Docking three modules: {train} + {Fo}' if joining else f'Docking two modules: {L} + {Fo}'
    intro = [f'{Fo} docks behind the docked pair {train}. The three modules become one train, {done}.' if joining else
             f'Module {Fo} docks behind module {L}. The two become one train, {done}.',
             'The follower finds the leader with its camera, drives in, and the leader\'s hook locks the two together.']
    legend = ['Module colours: H blue-grey, C sand, A light grey. Purple marks the part this skill moves: the hook.',
              'All motion is simulated in MuJoCo, re-played from the recorded trial.']
    return Scene(c, title, intro, legend, t0, t1, cam, steps, labels, inset=inset)


def scene_undock(c, row):
    """Undocking. Steps: the camera's gap check; the hook opens (read open by its sensor before any pull); the slow
    pull until the gap grows by about 1 cm; released, the follower backs away; the hook closes again."""
    v, tr = row['video'], c.w['trial'].get('leader_train', [])
    lead, fol = c.w['trial']['leader'], c.w['trial']['follower']
    L, Fo = NAME[lead], NAME[fol]
    front = train_name([*reversed(tr), lead])
    ang, gap = np.abs(np.degrees(c.joint(f'{lead.upper()}_hook'))), c.gap(lead, fol)
    t_start, t_end = v['start'], v['skill_end'] or v['trial_end']
    ph = {p[1]: p[0] for p in v['phases']}
    t_open = c.first(ang > 15, t_start)
    t_pull = c.first(gap > 0.0015, t_open or t_start)
    t_back = ph.get('back_off')
    t_shut = c.first(ang < 3, t_back) if t_back else None
    clear = gap[c.index(t_end)] * 100
    steps = [(t_start, f'{front}-{Fo} is docked. The undocking skill starts: {Fo} will leave {L}.',
              'Undocking is docking in reverse: the leader opens its hook and the follower backs away.')]
    if ph.get('check'):
        steps.append((ph['check'], f'{Fo}\'s camera reads the gap to {L}: {abs(gap[c.index(ph["check"])]) * 1000:.0f} mm. The two are docked.',
                      'The skill measures before it moves, so it can tell afterwards that the modules have come apart.'))
    if t_open:
        steps.append((t_open, f'{L} opens its hook (purple) and holds still.',
                      f'{Fo} waits until {L}\'s hook sensor reads open beyond doubt: pulling on a closed hook would drag {L} along.'))
    if t_pull:
        steps.append((t_pull, f'{Fo} backs away slowly (12 mm/s) until the gap grows by about 1 cm.',
                      f'Should {L} come along with {Fo}, the hook is still caught: {Fo} stops at once and tries again.'))
    if t_back:
        steps.append((t_back, f'Released: {Fo}\'s camera sees the gap open. {Fo} backs straight away to {clear:.0f} cm.', ''))
    if t_shut:
        steps.append((t_shut, f'{L} closes its hook again.', 'Both parts can now drive on their own, or dock again in another order.'))
    steps.append((t_end, f'Undocked: {front} and {Fo} are separate again.', ''))
    t0, t1 = t_start - 0.3, t_end + 1.5
    robots = [*tr, lead, fol]
    cam = side_cam(c, robots, t0, t1, box=BESIDE)
    hook = next(g for g in range(c.m.ngeom) if c.m.geom_bodyid[g] == c.m.body(f'{lead.upper()}_hook').id and c.m.geom_group[g] == 1)

    def labels(t):
        c.at(t)
        out = [(c.point(r.upper(), (0.075, 0.0, 0.125)), FULL[r], 'module', (0, -120)) for r in robots]
        out.append((np.array(c.d.geom_xpos[hook]), f'Hook of {L}', 'accent', (0, -260)))
        return out
    inset = dict(INSET, camera=f'{fol.upper()}_camera', mark=tag_mark(lead, fol), title=f'What {Fo}\'s camera sees')
    title = f'Undocking three modules: {front}-{Fo} into {front} + {Fo}' if tr else f'Undocking two modules: {L}-{Fo} into {L} + {Fo}'
    intro = [f'The docked train {front}-{Fo} splits: {Fo} leaves {L}' + (f', and {front} stays docked.' if tr else '.'),
             'The leader opens its hook, and the follower backs away slowly while its camera watches the gap.']
    legend = ['Module colours: H blue-grey, C sand, A light grey. Purple marks the part this skill moves: the hook.',
              'All motion is simulated in MuJoCo, re-played from the recorded trial.']
    return Scene(c, title, intro, legend, t0, t1, cam, steps, labels, inset=inset)


def _see_through(c, after):
    """From `after` on, the modules' bodies fade to see-through over 1 s (the box inside the passage shows)."""
    def f(t):
        return 1.0 - 0.72 * float(np.clip((t - after) / 1.0, 0.0, 1.0))
    return f


def scene_load(c, row, second=False):
    """Loading a standing box. Steps from the log: the front gate opens and the camera looks; the train lines up; it
    pushes the box over with the open gate's edge; the box lies; the train backs off and looks again; it drives over
    the box; the front gate closes behind it."""
    v, tr = row['video'], c.w['trial']
    rs = members(c)
    train, n = train_name(rs), len(rs)
    t_start = v['start']
    phases = v['phases']
    # load_second: two loads in a row; the second one's phases start at its second 'approach'
    k2 = [i for i, p in enumerate(phases) if p[1] == 'approach']
    runs = [phases[:k2[1]], phases[k2[1]:]] if second and len(k2) > 1 else [phases]
    bs = [tr['box'], tr['box_b']] if second else [tr['box']]
    gate = np.degrees(c.joint('HEAD_gate'))
    zs = c.bq[:, :, 2]
    steps, t_in = [], []
    tier = c.w['boxes'][bs[0]]['tier']
    c.at(t_start)
    ahead = float(np.hypot(*(c.bq[c._i, bs[0], :2] - c.point('HEAD', (0.0, 0.0, 0.0))[:2])))
    steps.append((t_start, f'The train {train} faces a standing {TIER_TXT[tier].split(" (")[0].lower()}, {ahead * 100:.0f} cm ahead.',
                  'Boxes start standing on end. The train must tip a box over before it can take it in.'))
    for j, (ph_list, b) in enumerate(zip(runs, bs)):
        ph = {p[1]: p[0] for p in ph_list}
        a0 = ph.get('approach', t_start)
        t_gate = c.first(gate > 10, a0 - 0.5)
        if j == 0:
            steps.append((min(a0, t_gate or a0), 'H opens its front gate (purple). A\'s rear gate stays closed.',
                          f'The passage under the train runs from H\'s front gate to A\'s rear gate. Boxes ride in it.'))
            steps.append((moving(c, 'head', a0) or a0, 'H\'s camera finds the box by its colour (inset). The train lines up with it.',
                          'The train moves only in straight runs and turns on the spot. After every move it stops and looks again.'))
        else:
            steps.append((a0, 'Next: H\'s camera finds the second box (inset). The first stays aboard.',
                          'With a box aboard, the front gate is closed for every move backwards, so the box cannot slide out.'))
        if 'tip' in ph:
            steps.append((ph['tip'], 'The train drives slowly at the box. The edge of the open gate pushes it over.',
                          'The gate\'s edge meets the standing box 6 cm up, so the box falls away from the train, along the push.'))
            t_fall = c.first(zs[:, b] < 0.035, ph['tip'])
            if t_fall:
                steps.append((t_fall, 'The box falls over and lies on the floor, along the push.', ''))
                t_bk = moving(c, 'head', t_fall, back=True)
                if t_bk and t_bk < ph.get('load', math.inf):
                    steps.append((t_bk, 'The train backs off and looks again, to line up with the box as it now lies.', ''))
        if 'load' in ph:
            steps.append((ph['load'], 'The train drives over the box at 12 cm/s. The box slides into the passage.',
                          'From here the robots are drawn see-through, so the box inside them shows.'))
            t_in.append(ph['load'])
        if 'close' in ph:
            steps.append((ph['close'], 'H closes its front gate. The box is shut in between the two gates.', ''))
    t_end = (runs[-1][-1][0] if second else (v['skill_end'] or v['trial_end'])) + 0.6
    steps.append((t_end, 'Loaded: the box lies on the floor inside the train and slides along with it.',
                  'It is not lifted. When the train drives, the closed gates push it: forward, A\'s rear gate; backward, H\'s front gate.'))
    t0, t1 = t_start - 0.3, t_end + 1.5
    cam = track(c, rs, t0, t1, rel=90.0, el=-28.0, box=BAND, boxes=bs)
    see = _see_through(c, t_in[0]) if t_in else None
    gates = {r: next(g for g in range(c.m.ngeom) if c.m.geom_bodyid[g] == c.m.body(f'{r.upper()}_gate').id and c.m.geom_group[g] == 1)
             for r in ('head', 'abdomen')}

    def labels(t):
        c.at(t)
        out = [(c.point(r.upper(), (0.075, 0.0, 0.125)), FULL[r], 'module', (0, -120)) for r in rs]
        out.append((np.array(c.d.geom_xpos[gates['head']]), 'Front gate of H', 'accent', (220, -170)))
        out.append((np.array(c.d.geom_xpos[gates['abdomen']]), 'Rear gate of A', 'part', (-200, 150)))
        for b in bs:
            P = np.array(box_pts(c, b))
            out.append((P.mean(0) + (0, 0, P[:, 2].max() - P[:, 2].mean()), TIER_TXT[c.w['boxes'][b]['tier']], f'box{c.w["boxes"][b]["tier"]}', (0, 150)))
        return out
    inset = dict(SMALL, camera='HEAD_camera', title='What H\'s camera sees', until=t_end,
                 mark=lambda s_, dr, t, w, h: [box_mark('HEAD_camera', b, until=ti)(s_, dr, t, w, h)
                                               for b, ti in zip(bs, t_in + [math.inf] * (len(bs) - len(t_in)))])
    if second:
        title = 'Loading a second box with one aboard: H-A'
        intro = ['The two-module train H-A takes in two tier 1 boxes, one after the other.',
                 'Its passage holds two tier 1 boxes, or one tier 2 box.']
    else:
        title = f'Loading a tier {tier} box: {"two" if n == 2 else "three"} modules ({train})'
        intro = [f'The train {train} takes a standing tier {tier} box into its passage, the tunnel under the train between its two gates.',
                 {1: 'A two-module train holds two tier 1 boxes, or one tier 2 box.',
                  2: 'A tier 2 box nearly fills the two-module passage (23.5 cm between the closed gates).',
                  3: 'Only the three-module train has room for the 32 cm tier 3 box (38.5 cm between the closed gates).'}[tier]]
    legend = ['Module colours: H blue-grey, C sand, A light grey. Purple marks the part this skill moves: the front gate.',
              'Boxes by tier: red tier 1 (11 cm), yellow tier 2 (21.5 cm), blue tier 3 (32 cm). All 5 cm square.']
    return Scene(c, title, intro, legend, t0, t1, cam, steps, labels, speed=1.5, inset=inset, see=see)


def tower_pts(c):
    T = c.w['tower']
    return [np.array([T['x'] + dx, T['y'] + dy, z]) for dx in (-0.025, 0.025) for dy in (-0.025, 0.025) for z in (0.0, 0.15)]


def floor_ring(cam, centre, r, n=96):
    """A circle of radius r on the floor around centre (x, y), projected (px)."""
    a = np.linspace(0, 2 * math.pi, n)
    return project(np.stack([centre[0] + r * np.cos(a), centre[1] + r * np.sin(a), np.full(n, 0.001)], 1), cam)


def dashed(dr, pts, fill, width=4, on=14, off=10):
    """A dashed polyline through pts (px)."""
    seg, carry, draw = [], 0.0, True
    for a, b in zip(pts[:-1], pts[1:]):
        L = float(np.hypot(*(b - a)))
        pos = 0.0
        while pos < L:
            step = min((on if draw else off) - carry, L - pos)
            p0, p1 = a + (b - a) * pos / L, a + (b - a) * (pos + step) / L
            if draw:
                dr.line([tuple(p0), tuple(p1)], fill=fill, width=width)
            pos += step
            carry += step
            if carry >= (on if draw else off) - 1e-9:
                carry, draw = 0.0, not draw


def scene_unload(c, row):
    """Unloading at the goal tower. Steps from the log: the rear lidar measures the tower and the train moves until its
    rear gate is gap_m from it; both gates open; the train drives forward off the boxes; both gates close."""
    v, tr = row['video'], c.w['trial']
    rs = members(c)
    train = train_name(rs)
    bs = list(tr['boxes'])
    tiers = [c.w['boxes'][b]['tier'] for b in bs]
    what = {(1, 1): 'two tier 1 boxes', (3,): 'one tier 3 box', (2,): 'one tier 2 box', (1,): 'one tier 1 box'}.get(tuple(sorted(tiers)), f'{len(bs)} boxes')
    ph = {p[1]: p[0] for p in v['phases']}
    t_start, t_end = v['start'], v['skill_end'] or v['trial_end']
    T = np.array([c.w['tower']['x'], c.w['tower']['y']])
    radius = c.w.get('delivery_radius', 0.5)

    def rear_gap(t):                                   # A's rear end to the tower's near face (m)
        c.at(t)
        return float(np.hypot(*(c.point('ABDOMEN', (0.15, 0.0, 0.0))[:2] - T))) - 0.025
    g0, gap = rear_gap(t_start), row.get('gap_m', 0.3)
    steps = [(t_start, f'{train} carries {what}. The goal tower (green) is {g0 * 100:.0f} cm behind it.',
              'The tower marks the delivery point. Bringing the train here is the mission\'s job; the skill does the rest.')]
    if 'position' in ph:
        steps.append((ph['position'], f'A\'s lidar measures the tower. The train {"backs up" if g0 > gap else "moves forward"} to {gap * 100:.0f} cm from it.', 'The lidar is the laser scanner on top of each module. With the gates '
                      'closed, the boxes ride along, pushed by a gate.'))
    if 'open' in ph:
        steps.append((ph['open'], 'Both gates open (purple): H\'s front gate and A\'s rear gate.',
                      'With both gates open the passage is a tunnel: the boxes lie still while the train moves over them.'))
    if 'eject' in ph:
        c.at(ph['eject'])
        p0 = c.point('HEAD', (0.0, 0.0, 0.0))
        c.at(ph.get('close', t_end))
        drove = float(np.hypot(*(c.point('HEAD', (0.0, 0.0, 0.0)) - p0)[:2]))
        steps.append((ph['eject'], f'The train drives forward at 15 cm/s, {drove * 100:.0f} cm, off the boxes.',
                      'The boxes stay on the floor where they lay, next to the tower.'))
    if 'close' in ph:
        steps.append((ph['close'], 'Both gates close.', ''))
    c.at(t_end)
    dist = [float(np.hypot(*(c.bq[c._i, b, :2] - T))) for b in bs]
    steps.append((t_end, f'Unloaded: {"both boxes lie" if len(bs) > 1 else "the box lies"} within {radius * 100:.0f} cm of the tower, delivered.',
                  'Box to tower: ' + ', '.join(f'{d * 100:.0f} cm' for d in dist) + f'. A box counts as delivered within {radius * 100:.0f} cm.'))
    t0, t1 = t_start - 0.3, t_end + 1.5
    cam = track(c, rs, t0, t1, rel=90.0, el=-34.0, box=(70, 300, W - 70, H - STRIP - 40), boxes=bs, extra=tower_pts(c))
    gates = {r: next(g for g in range(c.m.ngeom) if c.m.geom_bodyid[g] == c.m.body(f'{r.upper()}_gate').id and c.m.geom_group[g] == 1)
             for r in ('head', 'abdomen')}

    def labels(t):
        c.at(t)
        out = [(c.point(r.upper(), (0.075, 0.0, 0.125)), FULL[r], 'module', (0, -120)) for r in rs]
        out.append((np.array(c.d.geom_xpos[gates['head']]), 'Front gate of H', 'accent', (200, -150)))
        out.append((np.array(c.d.geom_xpos[gates['abdomen']]), 'Rear gate of A', 'accent', (-160, -170)))
        out.append((c.point('ABDOMEN', (0.086, 0.0, 0.11)), 'Lidar of A', 'part', (-60, -240)))
        out.append((np.array([*T, 0.15]), 'Goal tower (delivery point)', 'tower', (0, -130)))
        for b in bs:
            P = np.array(box_pts(c, b))
            out.append((P.mean(0) + (0, 0, P[:, 2].max() - P[:, 2].mean()), TIER_TXT[c.w['boxes'][b]['tier']], f'box{c.w["boxes"][b]["tier"]}', (0, 140)))
        return out

    def draw(scene, dr, t, cam):
        ring = floor_ring(cam, T, radius)
        dashed(dr, ring, (*MV.GREEN, 230), width=4)
        top = ring[np.argmin(ring[:, 1])]
        f = font(24, True)
        txt = f'Delivery zone: within {radius * 100:.0f} cm of the tower'
        dr.text((top[0], top[1] - 14), txt, font=f, fill=(*MV.GREEN, 255), anchor='md', stroke_width=4, stroke_fill=(255, 255, 255, 230))
    n = len(rs)
    title = f'Unloading at the goal: {"two" if n == 2 else "three"} modules ({train})'
    intro = [f'The train {train} leaves the {what} it carries at the goal tower.',
             'Both gates open and the train drives off the boxes. The boxes are never lifted: they only slide on the floor.']
    legend = ['Module colours: H blue-grey, C sand, A light grey. Purple marks the parts this skill moves: both gates.',
              'The robots are drawn see-through, so the boxes inside them show.']
    return Scene(c, title, intro, legend, t0, t1, cam, steps, labels, speed=1.0, draw=draw, see=lambda t: 0.28)


def _rates(c, r, half=0.1):
    """Module r's origin velocity (N, 2), yaw rate (N,) and wheel surface speeds forward (N, 2: left, right), central
    differences over +-half s."""
    p, yaw = c.org[r]
    k = max(1, int(round(half * c.h['hz'])))
    idx = np.arange(len(c.t))
    i0, i1 = np.clip(idx - k, 0, len(c.t) - 1), np.clip(idx + k, 0, len(c.t) - 1)
    dt = np.maximum(c.t[i1] - c.t[i0], 1e-6)
    v = (p[i1] - p[i0]) / dt[:, None]
    w = np.unwrap(yaw)
    om = (w[i1] - w[i0]) / dt
    wheels = np.stack([-(c.joint(f'{r.upper()}_wheel_{s}')[i1] - c.joint(f'{r.upper()}_wheel_{s}')[i0]) / dt * 0.03 for s in 'LR'], 1)
    return v, om, wheels


def scene_drive(c, row, carry=False):
    """Driving (one module alone, or a docked train), or transport (a docked train with boxes in its passage): the
    moves of the trial, each one train plan, with each wheel's speed (arrows), the turning centre during turns and
    each module's path."""
    v = row['video']
    rs = members(c)
    n, train = len(rs), train_name(rs)
    moves = v['moves']
    t_start, t_end = moves[0]['t0'], moves[-1]['t1']
    rates = {r: _rates(c, r) for r in rs}
    bs = list(c.w['trial'].get('boxes', [])) if carry else []
    steps = []
    for mv in moves:
        d, a = mv['distance_m'], mv['angle_deg']
        k0, k1 = c.index(mv['t0']), c.index(mv['t1'])
        turn = abs(a) > 1
        if turn:
            rate = abs(np.degrees(np.unwrap(c.org[rs[0]][1])[k1] - np.unwrap(c.org[rs[0]][1])[k0])) / max(mv['t1'] - mv['t0'], 1e-6)
            cap = f'Turn {abs(a):.0f} deg {"left" if a > 0 else "right"}, on the spot.'
            if n == 1:
                det = 'The two wheels turn the opposite way (purple arrows), so the module turns about the middle of its axle.'
            else:
                det = (f'The train turns about its middle (marked). Its {"end modules" if n == 3 else "two modules"} move sideways '
                       f'(black arrows), which wheels cannot drive: they slide. So the turn is slow, about {rate:.0f} deg/s.')
        else:
            cap = f'Drive {d * 100:.0f} cm forward.' if d > 0 else f'Back up {-d * 100:.0f} cm.'
            if n == 1:
                det = 'Both wheels turn at the same speed (purple arrows). Four skids at the corners slide on the floor.'
            else:
                det = 'Every module drives its own wheels on the same plan, and steers by the mean progress of all members.'
            if carry:
                det = ('The closed rear gate pushes the box along.' if d > 0 else 'The closed front gate pushes the box along.') + \
                      ' The box slides on the floor inside the passage.'
        steps.append((mv['t0'], cap, det))
    steps.append((t_end + 0.5, 'Done: back where the last move ends.' if not carry else 'Done: the boxes are still inside, between the closed gates.', ''))
    t0, t1 = t_start - 1.0, t_end + 1.5
    cam = track(c, rs, t0, t1, rel=60.0, el=-55.0, box=(70, 200, W - 70, H - STRIP - 40), boxes=bs, pad=0.22, smooth=2.0)

    def icr(i):
        """The turning centre (x, y) at row i, from the body's velocity and turn rate (averaged over +-0.25 s); None
        when not turning."""
        v_, om, _ = rates[rs[0]]
        if abs(om[i]) < 0.08:
            return None
        k = slice(max(0, i - 15), i + 16)
        p = c.org[rs[0]][0][k]
        return (p + np.stack([-v_[k, 1], v_[k, 0]], 1) / om[k, None]).mean(0)
    trail = {r: np.column_stack([c.org[r][0] + 0.075 * np.stack([np.cos(c.org[r][1]), np.sin(c.org[r][1])], 1),
                                 np.full(len(c.t), 0.001)]) for r in rs}

    def labels(t):
        c.at(t)
        out = [(c.point(r.upper(), (0.075, 0.0, 0.125)), FULL[r], 'module', (0, -110)) for r in rs]
        if n == 1:
            r = rs[0].upper()
            out.append(([c.point(r, (0.075, y, 0.03)) for y in (0.1025, -0.1025)], 'Two driven wheels', 'part', (0, 170)))
        for b in bs:
            P = np.array(box_pts(c, b))
            out.append((P.mean(0), TIER_TXT[c.w['boxes'][b]['tier']], f'box{c.w["boxes"][b]["tier"]}', (0, 170)))
        q = icr(c.index(t))
        if q is not None:
            out.append((np.array([q[0], q[1], 0.0]), 'Turning centre', 'part', (300, 40)))
        return out

    def draw(scene, dr, t, cam):
        i = c.index(t)
        for r in rs:                                   # each module's path so far
            k0 = c.index(t0)
            if i > k0 + 1:
                pts = project(trail[r][k0:i + 1:3], cam)
                col = tuple(int(255 * x * 0.62) for x in TINT[r.upper()])
                dr.line([tuple(p) for p in pts], fill=(*col, 220), width=5, joint='curve')
        for r in rs:                                   # wheel speeds
            v_, om, wh = rates[r]
            fwd = c.point(r.upper(), (-1.0, 0.0, 0.0)) - c.point(r.upper(), (0.0, 0.0, 0.0))
            for j, y in enumerate((0.1025, -0.1025)):
                sp = wh[i, j]
                if abs(sp) < 0.004:
                    continue
                P0 = c.point(r.upper(), (0.075, y * 1.22, 0.03))
                P1 = P0 + fwd * sp * 1.6
                a_, b_ = project(np.array([P0, P1]), cam)
                dr.line([tuple(a_), tuple(b_)], fill=(*(int(255 * x) for x in ACCENT), 255), width=9)
                u = (b_ - a_) / max(np.hypot(*(b_ - a_)), 1e-6)
                nrm = np.array([-u[1], u[0]])
                dr.polygon([tuple(b_ + u * 18), tuple(b_ - u * 4 + nrm * 13), tuple(b_ - u * 4 - nrm * 13)],
                           fill=(*(int(255 * x) for x in ACCENT), 255))
                scene.marks += seg_marks(a_, b_ + u * 18)
        q0 = icr(i)
        for r in (rs if q0 is not None and n > 1 else ()):   # during a turn: where each module's centre moves (black)
            k0, k1 = max(0, i - 6), min(len(c.t) - 1, i + 6)
            vel = (trail[r][k1] - trail[r][k0]) / max(c.t[k1] - c.t[k0], 1e-6)
            if np.hypot(*vel[:2]) < 0.004:
                continue
            P0 = c.point(r.upper(), (0.075, 0.0, 0.145))
            a_, b_ = project(np.array([P0, P0 + vel * 4.0]), cam)
            dr.line([tuple(a_), tuple(b_)], fill=(20, 20, 24, 255), width=7)
            u = (b_ - a_) / max(np.hypot(*(b_ - a_)), 1e-6)
            nrm = np.array([-u[1], u[0]])
            dr.polygon([tuple(b_ + u * 16), tuple(b_ - u * 4 + nrm * 11), tuple(b_ - u * 4 - nrm * 11)], fill=(20, 20, 24, 255))
            scene.marks += seg_marks(a_, b_ + u * 16)
        if q0 is not None:                             # a turn: a ring and a cross on the floor at its centre
            q = project(np.array([[q0[0], q0[1], 0.001]]), cam)[0]
            ring = floor_ring(cam, q0, 0.03, 40)
            dr.line([tuple(x) for x in ring], fill=(20, 20, 24, 255), width=5)
            dr.line([(q[0] - 16, q[1]), (q[0] + 16, q[1])], fill=(20, 20, 24, 255), width=4)
            dr.line([(q[0], q[1] - 16), (q[0], q[1] + 16)], fill=(20, 20, 24, 255), width=4)
    speed = 1.0 if t1 - t0 < 45 else 2.0
    if carry:
        title = f'Transport: {"two" if n == 2 else "three"} modules ({train}) carrying ' + \
                ('two tier 1 boxes' if len(bs) == 2 else f'a tier {c.w["boxes"][bs[0]]["tier"]} box')
        intro = [f'The docked train {train} drives a short course with boxes in its passage: forward, turns, forward.',
                 'The boxes are not lifted. They slide on the floor inside the train, pushed by its closed gates.']
    elif n == 1:
        title = f'Driving: {FULL[rs[0]]} alone'
        intro = [f'Module {NAME[rs[0]]} drives a short course on its own: forward, turns on the spot, and backwards.',
                 'Each module is a complete robot: two driven wheels, a camera, a lidar and its own computer.']
    else:
        title = f'Driving: {"two" if n == 2 else "three"} docked modules ({train})'
        intro = [f'The docked train {train} drives the same short course: forward, turns on the spot, and backwards.',
                 'Each module drives its own two wheels. All of them run one shared motion plan, so the train moves as one body.']
    legend = ['Purple arrows: how fast each wheel turns. ' + ('Black arrows, in turns: where each module actually moves. ' if n > 1 else '') + 'Lines: the paths.',
              'Module colours: H blue-grey, C sand, A light grey.' + (' The robots are drawn see-through, so the boxes show.' if carry else '')]
    return Scene(c, title, intro, legend, t0, t1, cam, steps, labels, speed=speed, draw=draw, see=(lambda t: 0.28) if carry else None)


def ground(cam, u, v, far=15.0):
    """The floor point (x, y) seen at pixel (u, v) of the main camera (at most `far` m away along the ray)."""
    az, el = math.radians(cam[4]), math.radians(cam[5])
    f = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    pos = np.array(cam[:3]) - cam[3] * f
    right = np.cross(f, (0, 0, 1))
    right /= np.linalg.norm(right)
    up = np.cross(right, f)
    d = f * (H / 2) / math.tan(math.radians(30.0) / 2) + right * (u - W / 2) - up * (v - H / 2)
    d /= np.linalg.norm(d)
    s_ = -pos[2] / d[2] if d[2] < -1e-6 else far
    return (pos + min(s_, far) * d)[:2]


def footprints(c):
    """The furniture's footprints on the floor (static): [(polygon (n, 2), is a seat or table top)]."""
    if not hasattr(c, '_fp'):
        c.at(c.t[0])
        c._fp = []
        for g in range(c.m.ngeom):
            name = c.m.geom(g).name
            if not name.startswith('obs'):
                continue
            R, sz, p = c.d.geom_xmat[g].reshape(3, 3), c.m.geom_size[g], c.d.geom_xpos[g]
            if c.m.geom_type[g] in (c.mj.mjtGeom.mjGEOM_BOX, c.mj.mjtGeom.mjGEOM_ELLIPSOID):
                P = [p + R @ (a * sz[0], b * sz[1], 0) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
            else:
                r = sz[0] if c.m.geom_type[g] != c.mj.mjtGeom.mjGEOM_MESH else c.m.geom_rbound[g]
                P = [p + (r * math.cos(a), r * math.sin(a), 0) for a in np.linspace(0, 2 * math.pi, 9)[:-1]]
            c._fp.append((np.array(P)[:, :2], name.endswith(('_seat', '_top'))))
    return c._fp


def minimap(c, t, cam, robots, size, trail=90.0, ring=False):
    """A drawn top view of the whole arena (+y up): walls, furniture, the goal tower, the boxes by tier colour, the
    modules in their tints with their paths over the last `trail` s, and the main camera's view (dashed)."""
    from PIL import Image, ImageDraw
    w_, h_ = size
    sx, sy = c.w['arena']['size']
    k = min((w_ - 24) / sx, (h_ - 24) / sy)

    def px(P):
        P = np.atleast_2d(P)
        return [(w_ / 2 + x * k, h_ / 2 - y * k) for x, y in P[:, :2]]
    img = Image.new('RGBA', size, (226, 229, 235, 255))
    dr = ImageDraw.Draw(img)
    dr.rectangle((*px((-sx / 2, sy / 2))[0], *px((sx / 2, -sy / 2))[0]), fill=(246, 247, 250, 255), outline=(70, 72, 80, 255), width=4)
    for P, top in footprints(c):
        dr.polygon(px(P), fill=(205, 205, 210, 255) if top else (120, 120, 126, 255), outline=(120, 120, 126, 255))
    T = c.w['tower']
    q = px((T['x'], T['y']))[0]
    if ring:                                             # the delivery zone
        R_ = float(c.w.get('delivery_radius', 1.25)) * k
        dashed(dr, np.array([(q[0] + R_ * math.cos(a), q[1] + R_ * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 73)]),
               (*MV.GREEN, 255), width=2, on=7, off=5)
    dr.ellipse((q[0] - 7, q[1] - 7, q[0] + 7, q[1] + 7), fill=(*MV.GREEN, 255), outline=(255, 255, 255, 255), width=2)
    i = c.index(t)
    for b in range(c.bq.shape[1]):
        q = px(c.bq[i, b, :2])[0]
        dr.rectangle((q[0] - 5, q[1] - 5, q[0] + 5, q[1] + 5), fill=(*MV.TIER[c.w['boxes'][b]['tier']], 255), outline=(40, 40, 44, 255))
    i0 = c.index(t - trail)
    for r in c.robots:                                   # paths, then the modules on top
        if r in robots and i > i0 + 2:
            col = tuple(int(255 * x * 0.55) for x in TINT[base(r).upper()])
            dr.line(px(c.org[r][0][i0:i + 1:4]), fill=(*col, 255), width=3)
    for r in c.robots:                                   # each module drawn 2.4x its size, with its letter
        p, a = c.org[r][0][i], c.org[r][1][i]
        Rz = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]) * 2.4
        mid = p + Rz @ (0.08, 0.0)
        P = [mid + Rz @ (x, y) for x, y in ((-0.09, -0.105), (0.09, -0.105), (0.09, 0.105), (-0.09, 0.105))]
        dr.polygon(px(np.array(P)), fill=(*(int(255 * x) for x in TINT[base(r).upper()]), 255), outline=(30, 30, 34, 255), width=2)
        ns = len({x[len(base(x)):] for x in c.robots})
        dr.text(px(mid)[0], tag(r, ns), font=font(15 if ns == 1 else 12, True), fill=(20, 20, 24, 255), anchor='mm')
    G = [ground(cam, u, v) for u, v in ((0, 0), (W, 0), (W, H - STRIP), (0, H - STRIP))]
    G = px(np.array(G + G[:1]))
    dashed(dr, np.array(G), (30, 30, 34, 230), width=2, on=8, off=6)
    return img


# ------------------------------------------------------------------------------------------------- team transitions
MISSIONS = ROOT / 'research/v2_20261123/v3/mj/mascot/runs'     # the v3 MuJoCo missions (state logs at 20 Hz)


def events(run, node):
    """A mission node's logged events (JSON lines after 'mission]: '), in order."""
    out = []
    for ln in (MISSIONS / run / 'trial' / f'{node}.log').read_text(errors='ignore').splitlines():
        i = ln.find('mission]: {')
        if i >= 0:
            try:
                out.append(json.loads(ln[i + 10:]))
            except ValueError:
                pass
    return out


def active(c, r, after, v_min=0.01, w_min=0.12):
    """The first time after `after` module r drives (faster than v_min m/s) or turns (faster than w_min rad/s)."""
    p, yaw = c.org[r]
    k = 6
    v, w = np.zeros(len(c.t)), np.zeros(len(c.t))
    dt = np.maximum(c.t[k:] - c.t[:-k], 1e-6)
    v[:-k] = np.hypot(*(p[k:] - p[:-k]).T) / dt
    yu = np.unwrap(yaw)
    w[:-k] = np.abs(yu[k:] - yu[:-k]) / dt
    return c.first((v > v_min) | (w > w_min), after)


def scene_transition(c, row):
    """A change of the team's make-up in a recorded mission (m2.py): split (H-C-A into H-A + C, or into three), merge
    (H-A + C into H-C-A), apart (H-A into H + A), regroup (H + A into H-A, or all three into H-C-A). Steps from the
    mission's events (the decision, Undock and Dock) and the motions read from the log."""
    kind, ev, t_dec, t_end = row['kind'], row['events'], row['t0'], row['t1']

    def at(what, lead=None, after=-math.inf):
        return next((e['t'] for e in ev if e['what'] == what and e['t'] >= after - 1e-6
                     and (lead is None or e.get('lead') == lead)), None)

    def hook(mod, after):
        return c.first(np.abs(np.degrees(c.joint(f'{mod.upper()}_hook'))) > 15, after)
    passage = {2: 23.6, 3: 38.6}
    focus = None                                         # the modules the camera keeps in, by time (default: all)
    steps, legend2 = [], 'Recorded in a full MuJoCo mission: the furniture and walls around belong to its arena.'
    if kind in ('split', 'split3'):
        robots = ['head', 'chest', 'abdomen']
        u1 = at('UNDOCK', ['head'])
        u2 = at('UNDOCK', ['chest'], u1)
        if kind == 'split':
            title = 'Split: H-C-A into H-A and C'
            intro = ['The docked train H-C-A splits into two units. H-A goes on carrying boxes, and C searches on its own.',
                     'Two undockings, C steps aside, and A docks behind H again. Each step is a skill shown in the earlier videos.']
            steps.append((t_dec, 'The team decides to split H-C-A into H-A and C.',
                          'Two units then work at once: H-A carries tier 1 and 2 boxes, and C searches the floor alone.'))
        else:
            title = 'Split into three: H-C-A into H, C and A'
            intro = ['The docked train H-C-A splits into three single modules, and each searches the floor on its own.',
                     'Two undockings, then C steps aside. A single module cannot carry a box: that takes H and A docked.']
            steps.append((t_dec, 'The team decides to split H-C-A into three: H, C and A.',
                          'Three units search at once. To carry a box, H and A must dock again, so the gates close it in at both ends.'))
        steps.append((hook('head', t_dec), 'Undock 1: H opens its hook, and C-A backs away from H.',
                      'This is the undocking skill. C and A stay docked to each other and move as one.'))
        steps.append((hook('chest', u1), 'Undock 2: C opens its hook, and A backs away from C.', ''))
        t_ab = moving(c, 'abdomen', u2, back=True)
        if t_ab:
            steps.append((t_ab, 'A backs off 12 cm more, so that C has room to turn.', ''))
        t_c = active(c, 'chest', (t_ab or u2) + 0.5)
        steps.append((t_c, 'C steps aside: back 5 cm, turn 90 deg, and drive 35 cm out of the way.', ''))
        if kind == 'split':
            t_up = moving(c, 'abdomen', t_c + 1.0)
            dk = at('DOCKING', ['head'], u2)
            steps.append((t_up, 'A drives up along the line behind H, to 17 cm from it.', ''))
            steps.append((dk, 'A docks behind H. This is the docking skill.',
                          'A steers on the AprilTag inside H, drives in, and H\'s hook locks the two together.'))
            t_done = at('DOCK', ['head'], dk)
            steps.append((t_done, 'Done: two units. H-A carries boxes, and C searches alone.',
                          f'H-A\'s passage between its closed gates is {passage[2]} cm long: it takes tier 1 and tier 2 boxes.'))
        else:
            t_done = at('split', None, u2)
            steps.append((t_done, 'Done: three units. H, C and A each search on their own.', ''))
        segs, track_kw = [(t_dec - 1.0, t_done + 2.0, 2.0)], dict(zoom=False)
    elif kind == 'merge':
        robots = ['head', 'chest', 'abdomen']
        spot = at('merge spot')
        u = at('UNDOCK', ['head'], spot)
        d1 = at('DOCKING', ['head'], u)
        k1 = at('DOCK', ['head'], d1)
        d2 = at('DOCKING', ['head', 'chest'], k1)
        t_done = at('DOCK', ['head', 'chest'], d2)
        title = 'Merge: H-A and C into H-C-A'
        intro = ['The units H-A and C dock again as one train, H-C-A, because a tier 3 box (32 cm) waits to be carried.',
                 f'Only the three docked have a passage long enough for it ({passage[3]} cm). C must dock between H and A.']
        steps.append((t_dec, 'The team decides to merge H-A and C into H-C-A.',
                      f'A tier 3 box is known, and nothing H-A can carry is left. Only H-C-A\'s {passage[3]} cm passage takes it.'))
        steps.append((active(c, 'head', t_dec), 'H-A drives to a meeting spot with room around it. C goes to wait beside it.', ''))
        steps.append((hook('head', spot), 'H opens its hook, and A backs away from H.', 'C must come in between H and A.'))
        t_ab = moving(c, 'abdomen', u, back=True)
        steps.append((t_ab, 'A backs off 68 cm more along the line, out of C\'s way.', ''))
        steps.append((active(c, 'chest', t_ab + 1.0), 'C comes in from the side, to the line behind H.', ''))
        steps.append((d1, 'C docks behind H. This is the docking skill.', ''))
        steps.append((active(c, 'abdomen', k1), 'H-C is docked. Now A drives to the line behind H-C.', ''))
        steps.append((d2, 'A docks behind H-C.', ''))
        steps.append((t_done, 'Done: H-C-A, one train. Its passage takes the tier 3 box.', ''))
        segs, track_kw = [(t_dec - 1.0, t_done + 2.0, 4.0)], dict(zoom=True, smooth=8.0)
    elif kind == 'apart':
        robots = ['head', 'abdomen']
        u = at('UNDOCK', ['head'])
        t_done = at('apart', None, u)
        title = 'Apart: H-A into H and A'
        intro = ['The docked pair H-A parts into two single modules, H and A, while C searches elsewhere.',
                 'With nothing aboard, three units search at once: H, C and A. The pair parts by the undocking skill.']
        steps.append((t_dec, 'The team decides to part H-A into H and A.',
                      'Nothing is aboard. As three single modules, the team searches more floor at once.'))
        steps.append((hook('head', t_dec), 'H opens its hook, and A backs away from H.', 'This is the undocking skill.'))
        t_ab = moving(c, 'abdomen', u, back=True)
        if t_ab:
            steps.append((t_ab, 'A backs off 12 cm more, so it has room to turn.', ''))
        steps.append((t_done, 'Done: H and A are apart. Each searches on its own.', ''))
        segs, track_kw = [(t_dec - 1.0, t_done + 2.0, 2.0)], dict(zoom=False)
    else:                                                # regroup, regroup3
        spot = at('regroup spot')
        if kind == 'regroup':
            robots = ['head', 'abdomen']
            dk = at('DOCKING', ['head'], spot)
            t_done = at('DOCK', ['head'], dk)
            title = 'Regroup: H and A into H-A'
            intro = ['Two single modules, H and A, dock again as the pair H-A, so that they can carry a box.',
                     'A box is carried inside a docked train, between H\'s front gate and A\'s rear gate.']
            steps.append((t_dec, 'The team decides to dock H and A again as H-A.',
                          f'A tier 2 box is known. H-A\'s {passage[2]} cm passage takes it, and C goes on searching.'))
            steps.append((active(c, 'head', t_dec), 'H drives to a spot with room behind it for A.', ''))
            steps.append((active(c, 'abdomen', spot), 'H waits there. A drives to the line behind H.', ''))
            steps.append((dk, 'A docks behind H. This is the docking skill.', ''))
            steps.append((t_done, 'Done: H-A, a two-module train, can carry the box.', ''))
            segs = [(t_dec - 1.0, dk - 2.0, 4.0), (dk - 2.0, t_done + 2.0, 2.0)]
            focus = lambda t: ['head'] if t < spot - 10.0 else ['head', 'abdomen']   # noqa: E731
            track_kw = dict(zoom=True, smooth=12.0, dmin=3.0)
        else:
            robots = ['head', 'chest', 'abdomen']
            d1 = at('DOCKING', ['head'], spot)
            k1 = at('DOCK', ['head'], d1)
            d2 = at('DOCKING', ['head', 'chest'], k1)
            t_done = at('DOCK', ['head', 'chest'], d2)
            title = 'Regroup all three: H, C and A into H-C-A'
            intro = ['Three single modules dock again as one train, H-C-A, to carry a tier 3 box (32 cm).',
                     f'Only the three docked have a passage long enough for it ({passage[3]} cm). C docks first, then A.']
            steps.append((t_dec, 'The team decides to dock all three again as H-C-A.',
                          f'A tier 3 box is known. Only H-C-A\'s {passage[3]} cm passage takes it.'))
            steps.append((active(c, 'head', t_dec), 'H drives to a meeting spot with room behind it for C and A.', ''))
            steps.append((active(c, 'chest', spot), 'H waits there. C drives to the line behind H.', ''))
            steps.append((d1, 'C docks behind H. This is the docking skill.', ''))
            steps.append((active(c, 'abdomen', k1), 'H-C is docked. Now A drives to the line behind H-C.', ''))
            steps.append((d2, 'A docks behind H-C.', ''))
            steps.append((t_done, 'Done: H-C-A, one train, can carry the tier 3 box.', ''))
            segs = [(t_dec - 1.0, d1 - 2.0, 8.0), (d1 - 2.0, t_done + 2.0, 3.0)]
            focus = lambda t: ['head'] if t < spot - 10.0 else ['head', 'chest'] if t < k1 else robots   # noqa: E731
            track_kw = dict(zoom=True, smooth=16.0, dmin=3.0)
    assert all(st[0] is not None for st in steps), [(st[1], st[0]) for st in steps]
    steps.sort(key=lambda st: st[0])
    t0, t1 = segs[0][0], segs[-1][1]
    has_mini = kind in ('merge', 'regroup', 'regroup3')  # the modules travel: a top view of the arena, top right
    cam = track(c, focus or robots, t0, t1, rel=60.0, el=-55.0, box=(70, 200, W - (520 if has_mini else 70), H - STRIP - 40), pad=0.15,
                **track_kw)

    def labels(t):
        c.at(t)
        out = [(c.point(r.upper(), (0.075, 0.0, 0.125)), FULL[r], 'module', (0, -110)) for r in robots]
        for b in range(c.bq.shape[1]):
            tier = c.w['boxes'][b]['tier']
            out.append((np.array(box_pts(c, b)).mean(0), TIER_TXT[tier], f'box{tier}', (0, 140)))
        T = c.w['tower']
        out.append((np.array([T['x'], T['y'], 0.15]), 'Goal tower', 'tower', (0, -130)))
        return out
    legend = ['Module colours: H blue-grey, C sand, A light grey. Purple: the hooks that lock docked modules together.',
              legend2]
    sx, sy = c.w['arena']['size']
    mh = 400                                             # the top view as tall as the arena's shape allows
    mw = int((mh - 24) * sx / sy + 24)
    mini = dict(robots=robots, at=(W - 30 - mw, 110), size=(mw, mh)) if has_mini else None
    return Scene(c, title, intro, legend, t0, t1, cam, steps, labels, segs=segs, mini=mini)



def lidar_hits(c, r, n=360):
    """Where module r's lidar beams (n, level in the module's frame, 10.5 cm up) end on something that is not a
    module: world points (k, 3)."""
    o = c.point(r.upper(), (0.086426, 0.0, 0.104797))
    R = c.d.xmat[c.m.body(r.upper()).id].reshape(3, 3)
    grp = np.array([1, 1, 1, 0, 1, 1], np.uint8)
    gid = np.zeros(1, np.int32)
    robots = {c.m.body(x.upper()).id for x in c.robots}
    out = []
    for a in np.linspace(0, 2 * math.pi, n, endpoint=False):
        v = R @ (math.cos(a), math.sin(a), 0.0)
        v[2] = 0.0
        v /= np.linalg.norm(v)
        d = c.mj.mj_ray(c.m, c.d, o, v, grp, 1, c.m.body(r.upper()).id, gid)
        if 0 <= d < 8.0 and c.m.body_rootid[c.m.geom_bodyid[gid[0]]] not in robots:
            out.append(o + d * v)
    return np.array(out)


def scene_search(c, row):
    """Search: a unit explores (the next patch of floor to look at), its lidar finds things, and H's camera names
    each (by colour and size: boxes by tier, the goal tower; anything else an obstacle). Steps from the mission's
    events; the lidar's beams drawn where they end; H's camera in an inset."""
    ev, t_from = row['events'], row['t0']
    first_box = next(e['t'] for e in ev if e['what'] == 'inspect' and e.get('kind') == 'box')
    t0, t1 = t_from, first_box + 4.0
    robots = ['head', 'chest', 'abdomen']
    looks = [e for e in ev if e['what'] in ('staged look', 'inspect') and e['t'] <= first_box + 1e-6 and e.get('ok', True)]
    n_obs = sum(1 for e in looks if e['what'] == 'inspect' and e['kind'] == 'obstacle')
    steps = [(t0, 'H-C-A searches the arena for boxes and the goal tower.',
              'Its lidar finds things around it (red dots). Its camera then tells what each thing is.')]
    k = 0
    for e in looks:
        at = lambda d: max(e['t'] - d, steps[-1][0] + 2.0)   # noqa: E731  (after the step before)
        if e['what'] == 'staged look':
            steps.append((at(6.0), 'Explore: the team picks a patch of floor not yet seen, and drives where H\'s camera sees it.',
                          'Which patch to look at next is a learned choice. The lidar meanwhile maps what stands on the floor.'))
        elif e['kind'] == 'obstacle':
            k += 1
            steps.append((at(3.0), f'H\'s camera looks at a thing the lidar found: no box colour, so an obstacle ({k} of {n_obs}).',
                          'Chair and table legs, a bag, a post: the map keeps them, and the robots drive around them.'))
        elif e['kind'] == 'box':
            tier = e['tier']
            c.at(e['t'])
            cam_xy = c.point('HEAD', (0.008, 0.034, 0.080))
            b = min((b for b in range(c.bq.shape[1]) if c.w['boxes'][b]['tier'] == tier), key=lambda b: np.linalg.norm(c.bq[c.index(e['t']), b, :3] - cam_xy))
            pose = 'tall' if c.bq[c.index(e['t']), b, 2] > 0.06 else 'long'
            steps.append((at(3.0), f'H\'s camera sees a {("red", "yellow", "blue")[tier - 1]} box {(11, 21.5, 32)[tier - 1]} cm {pose}: a tier {tier} box.',
                          'The camera names a thing by its colour and size: red, yellow and blue boxes are tier 1, 2 and 3; '
                          'the green post is the goal tower.'))
    ahead = lambda t: [c.point('HEAD', (x, y, 0.0)) for x in (-0.5, -1.0) for y in (-0.2, 0.2)]   # noqa: E731 (what H's camera sees)
    cam = track(c, robots, t0, t1, rel=60.0, el=-50.0, box=(70, 200, W - 560, H - STRIP - 40), pad=0.3, smooth=8.0, zoom=True,
                extra=ahead)
    look = dict(at=(W - 30 - 480, 110), size=(480, 360))

    def mark_all(scene, dr, t, w, h):
        cid = c.m.camera('HEAD_camera').id
        for b in range(c.bq.shape[1]):
            P = np.array(box_pts(c, b))
            v = (P - c.d.cam_xpos[cid]) @ c.d.cam_xmat[cid].reshape(3, 3)
            if (v[:, 2] < -0.05).all() and np.linalg.norm(P.mean(0) - c.d.cam_xpos[cid]) <= 1.0:
                mark(dr, c.cam_px('HEAD_camera', P, w, h), w, h, TIER_TXT[c.w['boxes'][b]['tier']].split(' (')[0])
        P = np.array(tower_pts(c))
        v = (P - c.d.cam_xpos[cid]) @ c.d.cam_xmat[cid].reshape(3, 3)
        if (v[:, 2] < -0.05).all() and np.linalg.norm(P.mean(0) - c.d.cam_xpos[cid]) <= 1.0:
            mark(dr, c.cam_px('HEAD_camera', P, w, h), w, h, 'Goal tower', colour=(40, 200, 90))
    inset = dict(look, camera='HEAD_camera', mark=mark_all, title='What H\'s camera sees')

    def dots(t):
        c.at(t)
        return lidar_hits(c, 'head')

    def labels(t):
        c.at(t)
        out = [(c.point(r.upper(), (0.075, 0.0, 0.125)), FULL[r], 'module', (0, -110)) for r in robots]
        out.append((c.point('HEAD', (0.086426, 0.0, 0.104797)), 'Lidar of H', 'part', (-260, 60)))
        for b in range(c.bq.shape[1]):
            tier = c.w['boxes'][b]['tier']
            out.append((np.array(box_pts(c, b)).mean(0), TIER_TXT[tier], f'box{tier}', (0, 140)))
        T = c.w['tower']
        out.append((np.array([T['x'], T['y'], 0.15]), 'Goal tower', 'tower', (0, -130)))
        return out
    title = 'Search: finding boxes and naming what is found'
    intro = ['The robots do not know where the boxes are. They search: the lidar finds things, and a camera names each.',
             'Here the docked train H-C-A searches at the start of a mission (a recorded MuJoCo mission, 3x speed).']
    legend = ['Red dots: where H\'s lidar beams end, a ring of distances 10.5 cm above the floor.',
              'Module colours: H blue-grey, C sand, A light grey. The furniture belongs to the arena.']
    return Scene(c, title, intro, legend, t0, t1, cam, steps, labels, speed=3.0, inset=inset, dots=dots)



# ------------------------------------------------------------------------------------------------- missions
def pretty(team):
    """'HA+C' -> 'H-A + C'."""
    return ' + '.join('-'.join(u) for u in team.split('+'))


def docked_units(c, mods):
    """For every log row, the units (front first) the modules form: lists of module names, by their poses (a follower's
    origin a pitch behind its leader's, in line)."""
    import mascot_sim as S
    n = len(c.t)
    behind = {}                                          # (lead, fol) -> bool per row
    for a in mods:
        (pa, ya) = c.org[a]
        ax = np.stack([np.cos(ya), np.sin(ya)], 1)
        for b in mods:
            if a == b or a.rstrip('23') == 'abdomen' or b.rstrip('23') == 'head':
                continue
            dv = c.org[b][0] - pa
            along = (dv * ax).sum(1) - S.PITCH
            side = ax[:, 0] * dv[:, 1] - ax[:, 1] * dv[:, 0]
            dyaw = np.abs((c.org[b][1] - ya + np.pi) % (2 * np.pi) - np.pi)
            behind[a, b] = (np.abs(along) < 0.012) & (np.abs(side) < 0.015) & (dyaw < math.radians(6))
    out = []
    for i in range(n):
        nxt = {a: b for (a, b), ok in behind.items() if ok[i]}
        has_lead = set(nxt.values())
        units = []
        for m in mods:
            if m in has_lead:
                continue
            u = [m]
            while u[-1] in nxt and len(u) < 3:
                u.append(nxt[u[-1]])
            units.append(u)
        out.append(units)
    return out


def scene_mission(c, row):
    """A whole recorded mission (one to three sets): a camera on the unit at work, the arena from above, captions from
    the missions' events (decisions, boxes named, loads, unloads, docking), each set's team and the boxes delivered."""
    ev, res = row['events'], row['result']
    sfx = ['', '2', '3'][:row.get('sets', 1)]
    ns = len(sfx)
    groups = [[f'{m}{s}' for m in ('head', 'chest', 'abdomen') if f'{m}{s}' in c.robots] for s in sfx]
    mods = [m for g in groups for m in g]
    full = {'H': 'head', 'C': 'chest', 'A': 'abdomen'}
    say = (lambda k: f'Set {k + 1}: ') if ns > 1 else (lambda k: '')
    # the events and the state log run on sim time; the judge's clock (the result's times) starts z = 4.0 s later
    # (its 'unloads' are the logged unloads' times - z). The trial ends once every box is delivered, before the last
    # Unload reports: that unload is never logged
    laid = []
    for k in range(ns):
        mine = []
        for e in ev:
            if e.get('set', 0) != k:
                continue
            if e['what'] == 'unload' and e.get('code') == 'OK':
                mine += [e['t']] * len(e.get('boxes') or [0])
            elif e['what'] == 'unload: blind':
                del mine[len(mine) - len(e.get('boxes') or [0]):]
        laid += mine
    z = float(np.median([a - b for a, b in zip(sorted(laid), res['unloads'])])) if laid and res.get('unloads') else 4.0
    t_end = float(res['time_s']) + z
    n_box, T = len(c.w['boxes']), c.w['tower']
    radius = float(c.w.get('delivery_radius', 1.25))
    ug = [docked_units(c, g) for g in groups]           # each set's units, row by row
    units = [sum((u[i] for u in ug), []) for i in range(len(c.t))]

    def team_at(t, k):
        return ' + '.join('-'.join(NAME[base(m)] for m in u) for u in sorted(ug[k][c.index(t)], key=lambda u: groups[k].index(u[0])))

    def mods_of(unit, k):
        return [full[x] + sfx[k] for x in unit if x in full]
    # delivered, by the judge's rule (mascot_mission.judge): the box's centre within the radius, not aboard a module's
    # footprint (half 0.08 x 0.12 m around base_link, 0.075 m behind the module frame, grown by 0.02) and still for 3 s
    P, nb = c.bq[:, :, :2], c.bq.shape[1]
    inside = np.linalg.norm(P - (T['x'], T['y']), axis=2) <= radius
    aboard = np.zeros(inside.shape, bool)
    for r in mods:
        o, yaw = c.org[r]
        ax = np.stack([np.cos(yaw), np.sin(yaw)], 1)
        d = P - (o + 0.075 * ax)[:, None, :]
        u_, v_ = (d * ax[:, None, :]).sum(2), ax[:, None, 0] * d[:, :, 1] - ax[:, None, 1] * d[:, :, 0]
        aboard |= (np.abs(u_) <= 0.10) & (np.abs(v_) <= 0.14)
    still = np.zeros(inside.shape, bool)
    for b in range(nb):
        a, ta = P[0, b], c.t[0]
        for i in range(len(c.t)):
            if np.linalg.norm(P[i, b] - a) > 0.005:
                a, ta = P[i, b], c.t[i]
            still[i, b] = c.t[i] - ta >= 3.0
    done = inside & ~aboard & still
    # what happens, when: captions (t, set, text, subject). The subject is what the camera shows while the caption is
    # up: (modules, points, fallback) - the whole units those modules are in, points such as the tower or the box
    # named, and the modules shown instead when the first spread wider than WIDE m; None keeps the one before
    caps, slow, TW = [], [], [(T['x'], T['y'])]

    def cap(t, k, text, ms=None, pts=(), fb=()):
        caps.append((t, k, say(k) + text, None if ms is None else (list(ms), list(pts), list(fb))))

    def letters(ms):
        return '-'.join(NAME[base(m)] for m in ms)

    def near_tower(u, k, t):                             # the tower in the picture too, when the unit is near it (one set
        i = c.index(t)                                   # unloads ~1 m from it; more sets ~1.7 m, their zone is 2 m)
        return TW if math.dist(np.mean([c.org[r][0][i] for r in mods_of(u, k)], 0), TW[0]) < 1.5 else ()
    caps.append((z, 0, 'The mission starts: H-C-A stands docked. Nothing is known yet.' if ns == 1 else
                 f'The mission starts: {["", "", "two", "three"][ns]} sets, each docked as H-C-A. Nothing is known yet.', (mods, [], groups[0])))
    # the last unload, not logged: its box is the one not yet delivered nearest the tower at the end; its caption comes
    # when that box was last 0.3 m farther from the tower than at the end, less 3 s (the train backs up from there)
    if res['delivered'] > len(laid):
        i = c.index(t_end)
        b = min((b for b in range(nb) if not done[i, b]), key=lambda b: math.dist(P[i, b], (T['x'], T['y'])))
        m = min(mods, key=lambda r: np.linalg.norm(c.org[r][0][i] - P[i, b]))
        k = next(k for k, g in enumerate(groups) if m in g)
        u = ''.join(NAME[base(x)] for x in next(u for u in units[i] if m in u))
        dist = np.linalg.norm(P[:i + 1, b] - (T['x'], T['y']), axis=1)
        far = np.flatnonzero(dist > dist[-1] + 0.3)
        ta = float(c.t[far[-1]]) - 3.0 if len(far) else t_end - 20.0
        cap(ta, k, f'{pretty(u)} backs up into the delivery zone to unload its last box.', mods_of(u, k), near_tower(u, k, ta))
        slow.append((ta - 1.0, t_end + 5.0))
    # events give places in their set's map frame (the unit's centre 'at', the object named 'xy'): each set's map ->
    # world transform, fitted to the units' true centres at the events (twice: the second time without the events
    # more than 0.2 m off, logged while the unit moved)
    to_world = []
    for k in range(ns):
        A, B = [], []
        for e in ev:
            if e.get('set', 0) == k and 'at' in e and e.get('unit'):
                i = c.index(e['t'])
                A.append(e['at'])
                B.append(np.mean([c.org[r][0][i] + 0.075 * np.array([np.cos(c.org[r][1][i]), np.sin(c.org[r][1][i])])
                                  for r in mods_of(e['unit'], k)], 0))
        A, B = np.array(A, float), np.array(B)
        keep = np.ones(len(A), bool)
        for _ in range(2):
            ca, cb = A[keep].mean(0), B[keep].mean(0)
            U_, _, Vt = np.linalg.svd((A[keep] - ca).T @ (B[keep] - cb))
            R = Vt.T @ np.diag([1.0, np.sign(np.linalg.det(Vt.T @ U_.T))]) @ U_.T
            keep = np.linalg.norm(A @ R.T + cb - R @ ca - B, axis=1) < 0.2
        to_world.append(lambda xy, R=R, p=cb - R @ ca: tuple(R @ np.asarray(xy, float) + p))
    found, dec = 0, [z] * ns                             # dec: each set's latest decision or meeting spot (undockings follow)
    for e in ev:
        t, w, u, k = e['t'], e['what'], e.get('unit', ''), e.get('set', 0)
        if t > t_end:
            break
        if w == 'compose' and e.get('want') != e.get('now'):
            cap(t, k, f'Decision: the team changes from {pretty(e["now"])} to {pretty(e["want"])}.', groups[k], fb=mods_of(u, k))
            dec[k] = t
        elif w == 'split: no room':
            cap(t, k, f'No room to split here: {pretty(u)} stays docked.', mods_of(u, k))
        elif w == 'split':
            cap(t, k, 'The split is done: three single modules.' if e.get('three') else 'The split is done: H-A and C.', groups[k], fb=mods_of(u, k))
        elif w == 'apart':
            cap(t, k, 'H-A has parted: H and A now search on their own.', mods_of('HA', k), fb=mods_of(u, k))
        elif w in ('merge spot', 'regroup spot') and e.get('ok'):
            cap(t, k, f'{pretty(u)} waits at a meeting spot with room behind it. The others dock to it.', groups[k], fb=mods_of(u, k))
            dec[k] = t
        elif w == 'UNDOCK':                              # logged when done: the skill takes about 11 s
            if e.get('code') == 'OK':
                cap(max(t - 11.0, dec[k] + 0.5), k, f'{NAME[base(e["lead"][-1])]} opens its hook, and {letters(e["fol"])} '
                    f'backs away from {letters(e["lead"])}.', e['lead'] + e['fol'])
            slow.append((t - 12.0, t + 1.0))
        elif w == 'DOCKING':
            t2 = next((x['t'] for x in ev if x['what'] == 'DOCK' and x.get('set', 0) == k and x['t'] >= t), t + 15.0)
            cap(t, k, f'{letters(e["fol"])} docks behind {letters(e["lead"])}.', e['lead'] + e['fol'])
            slow.append((t - 1.0, t2 + 1.0))
        elif w == 'dock' and e.get('code') == 'OK':
            cap(t, k, f'Docked: {pretty(e["lead"] + u)} is one train.', mods_of(e['lead'] + u, k))
        elif w == 'inspect' and e.get('ok') and e.get('kind') in ('box', 'tower'):
            if e['kind'] == 'box':
                found += 1
                text = f'{u[0]}\'s camera names a tier {e["tier"]} box (box {found} found).'
            else:
                text = f'{u[0]}\'s camera finds the goal tower.'
            cap(t, k, text, mods_of(u, k), [to_world[k](e['xy'])] if e.get('xy') else ())
        elif w == 'load':
            what = f'the tier {e["tier"]} box'
            text = {'OK': f'{pretty(u)} loads {what}.', 'REFUSED': f'{pretty(u)} does not push {what}: a safety check fails. It comes back later.',
                    'BLOCKED': f'{pretty(u)} cannot reach {what} for now. It comes back later.'}.get(e['code'], f'{pretty(u)}: loading {what} fails ({e["code"]}).')
            cap(t - 30.0, k, f'{pretty(u)} goes to load {what}.', mods_of(u, k))
            cap(t, k, text, mods_of(u, k))
            slow.append((t - 32.0, t + 1.0))
        elif w == 'unload':
            n_ = len(e.get('boxes', []))
            text = (f'{pretty(u)} leaves {"its box" if n_ == 1 else f"its {n_} boxes"} in the delivery zone.' if e['code'] == 'OK'
                    else f'{pretty(u)} cannot unload here for now ({e["code"].lower()}). It tries again.')
            cap(t - 25.0, k, f'{pretty(u)} backs up into the delivery zone to unload.', mods_of(u, k), near_tower(u, k, t - 25.0))
            cap(t, k, text, mods_of(u, k), near_tower(u, k, t))
            slow.append((t - 26.0, t + 1.0))
        elif w == 'park' and e.get('ok'):
            cap(t, k, f'{pretty(u)} parks out of the way.', mods_of(u, k))
    # searching: a long stretch with no caption is captioned by a search step in it (a drive to floor not seen yet:
    # the learned policy's 'staged look', the rule's 'sweep'; a look at a thing the lidar found that is no box), once
    search = ('sweep', 'staged look', 'inspect')
    for e in ev:
        t, k, u = e['t'], e.get('set', 0), e.get('unit', '')
        if t > t_end or not u or e['what'] not in search or not e.get('ok', True) or e.get('kind') in ('box', 'tower'):
            continue
        text = say(k) + f'{pretty(u)} searches the floor: {u[0]}\'s camera checks each thing the lidar finds.'
        last = max((x for x in caps if x[0] <= t), key=lambda x: x[0], default=None)
        if all(not (t - 40.0 < x[0] < t + 15.0) for x in caps) and (last is None or last[2] != text):
            caps.append((t, k, text, (mods_of(u, k), [], [])))
    # the last shot: the whole delivery zone with every box in it, the proof of what the caption says
    zone = TW + [(T['x'] + radius * math.cos(a), T['y'] + radius * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 8, endpoint=False)]
    caps.append((t_end, 0, f'Mission complete: all {res["delivered"]} boxes delivered, in {int(res["time_s"] // 60)} min {int(res["time_s"] % 60)} s.',
                 ([], zone, [])))
    caps = sorted((x for x in caps if z <= x[0] <= t_end), key=lambda x: x[0])
    # every caption stays READ s of video: one that comes less than READ s of sim time after the one before waits
    # (shown at most 1x speed), and the run slows down between two captions where READ s of video would not pass
    READ, FAST, SLOW, dt = 2.5, 20.0, 6.0, 0.25
    NICE = (1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 15.0, 20.0)
    shown = []
    for t, k, text, s in caps:
        shown.append((max(t, shown[-1][0] + READ) if shown else t, k, text, s))
    shown[-1] = (max(shown[-1][0], t_end), *shown[-1][1:])
    grid = np.arange(z, shown[-1][0] + 3.0, dt)
    v = np.full(len(grid), FAST)
    for a, b in slow:
        v[(grid >= a) & (grid < b)] = SLOW
    for a, b in zip([x[0] for x in shown], [x[0] for x in shown[1:]]):
        cell = (grid >= a) & (grid < b)
        if cell.any() and (dt / v[cell]).sum() < READ:
            v[cell] = np.minimum(v[cell], max(x for x in NICE if x <= max(1.0, (b - a) / READ)))
    segs, a0 = [], z
    for i in range(1, len(grid)):
        if v[i] != v[i - 1]:
            segs.append((a0, grid[i], v[i - 1]))
            a0 = grid[i]
    t0, t1 = z, grid[-1] + dt
    segs.append((a0, t1, v[-1]))
    steps = [(t, text, '') for t, k, text, s in shown]
    ft = np.concatenate([np.arange(a, b, s_ / FPS) for a, b, s_ in segs] + [[t1]])
    # the camera shows the subject of the caption on screen, so what is said is what is seen
    subs = [(a, s) for a, k, text, s in shown if s is not None]
    sa = np.array([a for a, s in subs])

    def sub_at(t):
        return max(int(np.searchsorted(sa, t + 1e-9, side='right')) - 1, 0)   # as the strip's caption: t + 1e-9

    def units_with(ms, t):                               # the whole units these modules are in at t
        ms = set(ms)
        return [r for u in units[c.index(t)] if ms & set(u) for r in u]

    def pts_of(rs, ex):                                  # the modules with room around them, the points with less
        pts = []
        for r in rs:
            m_ = c.point(r.upper(), (0.075, 0.0, 0.0))
            pts += c.corners(r) + [m_ + (dx, dy, 0.0) for dx in (-0.45, 0.45) for dy in (-0.45, 0.45)]
        for x, y in ex:
            pts += [np.array([x + dx, y + dy, 0.15]) for dx in (-0.2, 0.2) for dy in (-0.2, 0.2)]
        return pts
    az, el, box = 90.0, -52.0, (70, 200, W - 560, H - STRIP - 40)
    fs = ft[::3]                                         # every third frame, then smoothed and interpolated
    raw = []
    for t in fs:
        c.at(t)
        j = sub_at(t)
        raw.append((j, fit(pts_of(units_with(subs[j][1][0], t), subs[j][1][1]), az, el, box)))
    # a team spread wider than WIDE m (the robots too small to see) is shown, for the whole caption, by the unit that
    # reports the event
    WIDE = 4.5
    wide = {j for j, cam_ in raw if subs[j][1][2] and cam_[3] > WIDE}

    def who(t):                                          # the modules in the picture
        j = sub_at(t)
        return units_with(subs[j][1][2] if j in wide else subs[j][1][0], t)
    look, dist, sj = [], [], []
    for t, (j, cam_) in zip(fs, raw):
        if j in wide:
            c.at(t)
            cam_ = fit(pts_of(who(t), subs[j][1][1]), az, el, box)
        look.append(cam_[:3])
        dist.append(max(cam_[3], 2.2))
        sj.append(j)
    look, dist, sj = np.array(look), np.array(dist), np.array(sj)
    # a new subject more than 1 m away, or 1.5 times nearer or farther, is a cut: a pan would show the empty floor
    # between them, a slow zoom the whole arena
    seg = np.r_[0, np.cumsum((np.diff(sj) != 0) & ((np.linalg.norm(np.diff(look, axis=0), axis=1) > 1.0)
                                                   | (np.abs(np.diff(np.log(dist))) > math.log(1.5))))]
    # smoothed over HW s of sim on both sides, never across a cut (a window counted in frames reaches farther back than
    # ahead where the run slows down, and the camera lags behind the unit)
    HW = 6.0

    def smooth(a, op):
        out = np.empty_like(a)
        for i in range(len(fs)):
            lo, hi = np.searchsorted(seg, seg[i]), np.searchsorted(seg, seg[i], side='right')
            h = min(HW, fs[i] - fs[lo], fs[hi - 1] - fs[i])
            u = np.linspace(fs[i] - h, fs[i] + h, 25)
            out[i] = op(np.stack([np.interp(u, fs[lo:hi], a[lo:hi, j]) for j in range(a.shape[1])], 1), axis=0)
        return out
    dist = smooth(smooth(dist[:, None], np.max), np.mean)[:, 0]
    look = smooth(look, np.mean)

    def cam(t):
        i = int(np.clip(np.searchsorted(fs, t), 1, len(fs) - 1))
        if seg[i] != seg[i - 1]:                         # a cut between these two samples: when the caption changes
            j = i if sub_at(t) == sj[i] else i - 1
            return (*(float(x) for x in look[j]), float(dist[j]), az, el)
        return (*(float(np.interp(t, fs, look[:, j])) for j in range(3)), float(np.interp(t, fs, dist)), az, el)

    def labels(t):
        c.at(t)
        out = [(c.point(r.upper(), (0.075, 0.0, 0.125)), tag(r, ns), 'module', (0, -90)) for r in mods]
        rs = who(t)
        near = [c.point(r.upper(), (0.075, 0.0, 0.0)) for r in rs] or [np.array([T['x'], T['y'], 0.0])]   # the zone shot: no module
        for b in range(c.bq.shape[1]):
            P_ = np.array(box_pts(c, b)).mean(0)
            if min(np.linalg.norm(P_[:2] - q[:2]) for q in near) < 1.6 and math.dist(P_[:2], (T['x'], T['y'])) > radius:
                out.append((P_, f'Tier {c.w["boxes"][b]["tier"]}', f'box{c.w["boxes"][b]["tier"]}', (0, 110)))
        out.append((np.array([T['x'], T['y'], 0.15]), 'Goal tower', 'tower', (0, -120)))
        f0 = np.mean([q[:2] for q in near], 0)
        reach, most = (1.6, 3) if rs else (radius + 1.2, 5)   # the zone shot names the furniture around the zone (a yellow bag is no box)
        furn_near = sorted(((math.dist((o['x'], o['y']), f0), j, o) for j, o in enumerate(c.w.get('obstacles', []))
                            if math.dist((o['x'], o['y']), f0) < reach), key=lambda x: x[0])
        for _, _, o in furn_near[:most]:                    # the nearest furniture: what it is (bags can be red, like tier 1)
            out.append((np.array([o['x'], o['y'], {'table': 0.72, 'chair': 0.45}.get(o['kind'], 0.15)]), o['kind'].capitalize(), 'part', (0, -80)))
        a = math.atan2(f0[1] - T['y'], f0[0] - T['x'])
        out.append((np.array([T['x'] + radius * math.cos(a), T['y'] + radius * math.sin(a), 0.0]), f'Delivery zone: {radius:g} m', 'tower', (0, 100)))
        return out

    def delivered(t):
        return int(res['delivered']) if t >= t_end else int(done[c.index(t)].sum())
    tiers = sorted({b['tier'] for b in c.w['boxes']})
    furn = len(c.w.get('obstacles', []))
    title = (f'{row["title"]}: {["one set", "two sets", "three sets"][ns - 1]}, {n_box} boxes (tiers {", ".join(map(str, tiers))}), '
             + (f'{furn} pieces of furniture' if furn else 'no furniture'))
    if ns == 1:
        intro = [f'H-C-A must bring every box to the green goal tower. A box counts once it lies inside the green dashed circle ({radius:g} m).',
                 'The learned policy chooses when the team splits and docks, where to search and which box to fetch. '
                 'All motions are the skills of the earlier videos.']
    else:
        intro = [f'{["", "", "Two", "Three"][ns]} sets, each docked as H-C-A, must bring every box to the green goal tower. A box counts once it lies inside '
                 f'the green dashed circle ({radius:g} m).',
                 ('The learned policy runs on each set: it chooses' if row.get('policy') != 'rule' else
                  'Here a rule-based policy runs on each set, not the learned one: it chooses')
                 + ' when the set splits and docks, where to search and which box to fetch. The sets share what they find.']
    if furn:
        intro.append('Chairs, tables and bags are furniture: the robots map them and drive around them.')
    legend = [f'Top right: the whole arena from above (dashed: what the main view shows). {FAST:g}x speed, slower during skills.',
              'Boxes: red tier 1 (11 cm), yellow tier 2 (21.5 cm), blue tier 3 (32 cm).'
              + ('' if ns == 1 else ' ' + ' '.join(f'Set {k + 1}: H{k + 1}, C{k + 1}, A{k + 1}.' for k in range(ns)))]
    sx, sy = c.w['arena']['size']
    mh = min(400, int(356 * sy / sx + 24))              # at most 380 px wide: the title must fit left of it
    mw = int((mh - 24) * sx / sy + 24)
    assert font(42, True).getbbox(f'{row["number"]}.  {title}')[2] + 90 < W - 30 - mw - 6 - 16, f'title runs under the minimap: {title}'
    c.ring = ((T['x'], T['y']), radius)
    c.follow_shadows()
    c.see_through_furniture()
    sc = MissionScene(c, title, intro, legend, t0, t1, cam, steps, labels, segs=segs,
                      mini=dict(robots=mods, at=(W - 30 - mw, 110), size=(mw, mh), ring=True))
    team = (lambda t: f'Team now: {team_at(t, 0)}.') if ns == 1 else (lambda t: '   '.join(f'Set {k + 1}: {team_at(t, k)}.' for k in range(ns)))
    sc.status = lambda t: f'{team(t)}   Boxes delivered: {delivered(t)} of {n_box}.'
    sc.zero, sc.t_end, sc.who, sc.to_world = z, t_end, who, to_world
    return sc


class MissionScene(Scene):
    """A mission's strip: the mission time, the latest event's caption, the team and the boxes delivered."""

    def _strip(self, dr, t, intro):
        dr.rectangle((0, H - STRIP, W, H), fill=(24, 26, 32, 242))
        if intro:                                        # the picture stands still: no speed
            for j, ln in enumerate(self.legend[:2]):
                dr.text((60, H - STRIP + 40 + 50 * j), ln, font=font(28), fill=(215, 218, 226, 255), anchor='lm')
            return
        v = next((v for a, b, v in self.segs if t < b), self.segs[-1][2])
        dr.text((W - 50, H - STRIP + 40), f'{v:g}x speed', font=font(26), fill=(170, 175, 186, 255), anchor='rm')
        tt = max(0.0, min(t, getattr(self, 't_end', self.t1 - 3.0)) - self.zero)
        dr.text((60, H - STRIP + 40), f'{int(tt // 60)}:{int(tt % 60):02d}', font=font(34, True), fill=(150, 200, 255, 255), anchor='lm')
        dr.text((60, H - STRIP + 84), 'mission time', font=font(22), fill=(150, 200, 255, 255), anchor='lm')
        k = max((i for i, st in enumerate(self.steps) if st[0] <= t + 1e-9), default=None)
        if k is not None:
            main = self.steps[k][1]
            room = W - 250 - 300
            size = next((z for z in (34, 32, 30, 28) if font(z, True).getbbox(main)[2] <= room), 28)
            assert font(size, True).getbbox(main)[2] <= room + 60, f'caption too long: {main}'
            dr.text((250, H - STRIP + 40), main, font=font(size, True), fill=(255, 255, 255, 255), anchor='lm')
        dr.text((250, H - STRIP + 94), self.status(t), font=font(28), fill=(215, 218, 226, 255), anchor='lm')


SCENES = {                                           # the video's number, its trial, the parts in purple, its scene
    'dock_ha': (1, 'dock_ha', ('leader hook',), scene_dock),
    'dock_join': (2, 'dock_join', ('leader hook',), lambda c, row: scene_dock(c, row, joining=True)),
    'undock_ha': (3, 'undock_ha', ('leader hook',), scene_undock),
    'undock_hc_a': (4, 'undock_hc_a', ('leader hook',), scene_undock),
    'load_t1': (5, 'load_t1', ('HEAD_gate',), scene_load),
    'load_t2': (6, 'load_t2', ('HEAD_gate',), scene_load),
    'load_t3': (7, 'load_t3', ('HEAD_gate',), scene_load),
    'load_second': (8, 'load_second', ('HEAD_gate',), lambda c, row: scene_load(c, row, second=True)),
    'unload_2': (9, 'unload_2', ('gate',), scene_unload),
    'unload_3': (10, 'unload_3', ('gate',), scene_unload),
    'drive_h': (11, 'drive_h', (), scene_drive),
    'drive_c': (12, 'drive_c', (), scene_drive),
    'drive_a': (13, 'drive_a', (), scene_drive),
    'drive_2': (14, 'drive_2', (), scene_drive),
    'drive_3': (15, 'drive_3', (), scene_drive),
    'carry_2': (16, 'carry_2', (), lambda c, row: scene_drive(c, row, carry=True)),
    'carry_3': (17, 'carry_3', (), lambda c, row: scene_drive(c, row, carry=True)),
    'split': (18, ('1set_710002_H1split', 'node10', 4.9, 'split'), ('HEAD_hook', 'CHEST_hook'), scene_transition),
    'split3': (19, ('1set_710000_L0', 'node10', 81.2, 'split3'), ('HEAD_hook', 'CHEST_hook'), scene_transition),
    'merge': (20, ('1set_710004_H1split', 'node10', 59.2, 'merge'), ('HEAD_hook', 'CHEST_hook'), scene_transition),
    'apart': (21, ('2set_720002_L0', 'node20', 344.3, 'apart'), ('HEAD_hook',), scene_transition),
    'regroup': (22, ('1set_710005_named', 'node10', 73.2, 'regroup'), ('HEAD_hook',), scene_transition),
    'regroup3': (23, ('1set_710002_named', 'node10', 92.2, 'regroup3'), ('HEAD_hook', 'CHEST_hook'), scene_transition),
    'search': (24, ('1set_710005_L0', 'node10', 28.0, 'search'), (), scene_search),
    'mission_t12': (25, ('1set_710000_L0', 'node10', 0.0, 'mission'), (), scene_mission),
    'mission_t123': (26, ('1set_710002_L0', 'node10', 0.0, 'mission'), (), scene_mission),
    'mission_t13': (27, ('1set_710004_L0', 'node10', 0.0, 'mission'), (), scene_mission),
    'mission_free': (28, (str(ROOT / 'runs/video_1215/missions/1set_710007_free'), 'node10', 0.0, 'mission'), (), scene_mission),
    'mission_2set': (29, ('2set_720001_L0', ('node20', 'node21'), 0.0, 'mission'), (), scene_mission),
    'mission_3set': (30, ('3set_730000_named', ('node30', 'node31', 'node32'), 0.0, 'mission'), (),
                     lambda c, row: scene_mission(c, dict(row, policy='rule'))),
}
MISSION_TITLE = {25: 'Mission 1', 26: 'Mission 2', 27: 'Mission 3', 28: 'Mission 4', 29: 'Mission 5', 30: 'Mission 6'}


def pick(trial, seed=None):
    """(state prefix, result row) of the trial's lowest passed seed (or the given seed). The state log is named by its
    world's seed, which is the trial seed + 1000 k or 100000 k (vtrials draws worlds until one fits the scene)."""
    if isinstance(trial, tuple):                     # a team transition in a recorded mission: from its decision on
        run, node, t_dec, kind = trial
        st = sorted((MISSIONS / run / 'state').glob('state_*.json'))
        assert len(st) == 1, (run, st)
        nodes = node if isinstance(node, tuple) else (node,)   # a mission of several sets: one node each, set by set
        ev = sorted((dict(e, set=k) for k, n in enumerate(nodes) for e in events(run, n)), key=lambda e: e['t'])
        row = dict(kind=kind, t0=t_dec, t1=None, sets=len(nodes), events=[e for e in ev if e['t'] >= t_dec - 0.05])
        if kind == 'mission':
            row['result'] = json.loads((MISSIONS / run / 'result.jsonl').read_text().splitlines()[0])
        return str(st[0])[:-5], row
    d = RUNS / trial
    rows = sorted((json.loads(x) for x in (d / 'result.jsonl').read_text().splitlines() if x.strip()), key=lambda r: r['seed'])
    r = next((r for r in rows if (r['seed'] == seed if seed is not None else r['ok'])), None)
    if r is None:
        raise SystemExit(f'{trial}: no passed trial' if seed is None else f'{trial}: no seed {seed}')
    st = [p for p in (d / 'state').glob('state_*.json') if int(p.stem[6:]) % 1000 == r["seed"]]
    assert len(st) == 1, (trial, r['seed'], st)
    return str(st[0])[:-5], r


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('scene', choices=sorted(SCENES))
    ap.add_argument('--seed', type=int)
    ap.add_argument('--png', nargs=2, action='append', metavar=('T', 'OUT'))
    ap.add_argument('--out')
    a = ap.parse_args()
    number, trial, accent, make = SCENES[a.scene]
    prefix, row = pick(trial, a.seed)
    if accent == ('leader hook',):                   # docking and undocking: only the leader's hook moves
        accent = (f"{json.loads(Path(prefix + '.json').read_text())['world']['trial']['leader'].upper()}_hook",)
    c = Clip(prefix, accent)
    if isinstance(row, dict) and row.get('kind') == 'mission':
        row['title'], row['number'] = MISSION_TITLE[number], number
    s = make(c, row)
    s.number = number
    ts = s.times()
    if a.png:
        h0 = int(s.hold0 * FPS)
        for t, out in a.png:
            n = min(int(t[1:]) if t.startswith('i') else h0 + int(np.searchsorted(ts[h0:], float(t))), len(ts) - 1)
            tic = time.time()
            s.frame(float(ts[n]), n).save(out)
            print(f'{out}: frame {n}, t = {ts[n]:.2f} ({time.time() - tic:.2f} s)')
        return
    out = Path(a.out or HERE / 'out' / f'{number:02d}_{a.scene}.mp4')
    out.parent.mkdir(parents=True, exist_ok=True)
    ff = subprocess.Popen(['/usr/bin/ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}',
                           '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-preset', 'medium', '-crf', '18', '-pix_fmt', 'yuv420p',
                           '-movflags', '+faststart', str(out)], stdin=subprocess.PIPE)
    tic = time.time()
    for n, t in enumerate(ts):
        ff.stdin.write(s.frame(float(t), n).tobytes())
        if n % 300 == 0:
            print(f'  {n}/{len(ts)} frames, {(time.time() - tic) / (n + 1):.2f} s per frame', flush=True)
    ff.stdin.close()
    ff.wait()
    print(f'{out}: {len(ts)} frames ({len(ts) / FPS:.1f} s), {time.time() - tic:.0f} s')


if __name__ == '__main__':
    main()
