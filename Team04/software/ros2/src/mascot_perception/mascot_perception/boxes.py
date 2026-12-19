"""Coloured boxes and the green tower in one camera image.

1. Colour: each class is a hue window with a saturation and brightness floor (HSV); a small opening and closing
   clean the mask and every connected blob is a candidate. Tier 1 red, tier 2 yellow, tier 3 blue, tower green.
   A face turned from the light in a dim room is darker than the floor (a blue box's: V 17-34 at ambient 0.1) and
   its hue, from values that small, is noise: half its pixels fell out of the mask, the opening broke it into specks,
   and a box went unseen, or, seen end on, its lit top alone made a blob whose near edge (50 mm up) passed for the
   floor line: the box 0.25-0.6 m too far and confirmed. So the mask grows from the pixels that pass (or pass DARK:
   darker, but that saturated) into the pixels around them of the class's hue and WEAK saturation and brightness,
   judged on the image blurred over WEAK['blur'] px (the noise averaged out; a pixel mixing floor and box is not
   saturated enough): the shaded face joins the lit one.
2. Floor geometry (see camera.FloorCamera): in each image column the blob's lowest pixel is where the object meets
   the floor, so it has a floor position. Those points give the near bottom edge(s): footprint width and length,
   the axis of a lying box, where it stands. The blob's top edge gives its height above that footprint.
3. Checks against the known sizes: 50 mm wide; lying 50 mm high and 110 / 215 / 320 mm long; standing 110 / 215 /
   320 mm high; the tower 50 x 50 x 150 mm. A blob of a box colour but not a box's size (a bag, a chair) is dropped.
   Where colour and size disagree (a lying red box 215 mm long) the detection is marked uncertain: look again closer.

detect() returns a list of dicts: cls, uncertain, standing, xy (the object's centre on the floor, robot frame m),
axis (unit, lying boxes), face (a standing box's: the robot-frame angle of a face's normal, the push square to it,
within NEAR and wholly in view; else None), length_m / height_m (what could be measured), whole (both ends and the bottom in view),
px, bbox.
"""
import math

import cv2
import numpy as np

CLASSES = {                       # hue centre and half-width (deg), saturation and value floors (0..255)
    'tier1': dict(hue=0.0, width=18.0, s_min=110, v_min=20),
    'tier2': dict(hue=50.0, width=16.0, s_min=110, v_min=20),
    'tier3': dict(hue=226.0, width=22.0, s_min=100, v_min=20),
    'tower': dict(hue=134.0, width=24.0, s_min=90, v_min=20),
}
DARK = dict(s_min=160, v_min=10)  # a shaded face: darker, but saturated (a grey's noise stays well under 160)
WEAK = dict(s_min=100, v_min=6, blur=5)   # what joins a blob that passes (judged on the image blurred)
LENGTH = {'tier1': 0.110, 'tier2': 0.215, 'tier3': 0.320, 'tower': 0.150}   # long side (the tower's height)
WIDTH = 0.050
MIN_PX = 150                      # smaller blobs are too far or too hidden to measure


def hue_lut(p):
    """1 for the hue codes (0..255 over 360 deg) within the class's window: the same float32 sums as per pixel."""
    h = np.arange(256, dtype=np.float32) * (360.0 / 256.0)
    return (np.abs((h - p['hue'] + 180.0) % 360.0 - 180.0) <= p['width']).astype(np.uint8)


def colour_masks(rgb, classes=CLASSES):
    """{class: bool mask} from an RGB image."""
    hue, sat, val = cv2.split(cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV_FULL))  # hue 0..255 over 360 deg
    hue_b, sat_b, val_b = cv2.split(cv2.cvtColor(cv2.blur(rgb, (WEAK['blur'], WEAK['blur'])), cv2.COLOR_RGB2HSV_FULL))
    dark = (sat >= DARK['s_min']) & (val >= DARK['v_min'])
    weak_sv = (sat_b >= WEAK['s_min']) & (val_b >= WEAK['v_min'])
    out = {}
    k3, k5 = np.ones((3, 3), np.uint8), np.ones((5, 5), np.uint8)
    for c, p in classes.items():
        lut = hue_lut(p)
        strong = cv2.LUT(hue, lut).view(bool) & (((sat >= p['s_min']) & (val >= p['v_min'])) | dark)
        if not strong.any():
            out[c] = np.zeros(hue.shape, bool)
            continue
        weak = (cv2.LUT(hue_b, lut).view(bool) & weak_sv) | strong
        n, lab, st, _ = cv2.connectedComponentsWithStats(weak.view(np.uint8), connectivity=8)
        m = np.zeros(hue.shape, np.uint8)
        for k in np.unique(lab[strong]):                                   # the weak parts that touch a strong one
            if k:
                x, y, w, h = st[k, :4]
                m[y:y + h, x:x + w] |= (lab[y:y + h, x:x + w] == k).view(np.uint8)
        out[c] = cv2.morphologyEx(cv2.morphologyEx(m, cv2.MORPH_OPEN, k3), cv2.MORPH_CLOSE, k5).astype(bool)
    return out


def bottom_edges(cam, blob, x0, x1):
    """Floor points under the blob's lowest pixel per column, and one or two straight edges through them. Only
    columns where the lower boundary runs nearly level are used: with the camera tilted down, a box's vertical edges
    slant in the image, and in the columns they cross the lowest pixel is on that edge, not on the floor. Columns
    cut by the image bottom are skipped too."""
    H = blob.shape[0]
    cols, rows = [], []
    for u in range(x0, x1 + 1):
        r = np.flatnonzero(blob[:, u])
        if len(r) and r[-1] < H - 1:
            cols.append(u)
            rows.append(r[-1] + 0.5)                                       # the boundary below the last pixel
    if len(cols) < 6:
        return None, []
    rows_a = np.asarray(rows)
    step = np.abs(np.diff(rows_a))
    steep = np.zeros(len(rows_a), bool)
    steep[:-1] |= step > 2.5
    steep[1:] |= step > 2.5
    keep = ~steep
    for i in range(len(keep)):                                             # trim the slanted ends from each side
        if keep[i]:
            break
        keep[i] = False
    cols, rows = list(np.asarray(cols)[keep]), list(rows_a[keep])
    if len(cols) < 6:
        return None, []
    P = cam.floor(np.column_stack([cols, rows]))
    ok = ~np.isnan(P[:, 0])
    P, cols = P[ok], np.asarray(cols)[ok]
    if len(P) < 6:
        return None, []
    near = np.linalg.norm(P - np.median(P, axis=0), axis=1) < 0.35   # no box's footprint is longer: a column at the blob's
    P, cols = P[near], cols[near]                                      # side reaching down only part way (its lowest pixel up
    if len(P) < 6:                                                     # a vertical edge) put a standing box's footprint 2.3 m
        return None, []                                                # long, and the box near the gate went unseen
    keep = [i for i in range(len(P)) if np.linalg.norm(P[i] - np.median(P[max(0, i - 3):i + 4], axis=0)) < 0.015]
    P = P[keep]
    if len(P) < 6:
        return None, []
    a, b = P[0], P[-1]
    ab = (b - a) / max(np.linalg.norm(b - a), 1e-9)
    dist = np.abs((P[:, 0] - a[0]) * ab[1] - (P[:, 1] - a[1]) * ab[0])
    k = int(np.argmax(dist))
    segs = [P[:k + 1], P[k:]] if dist[k] > 0.004 and 3 < k < len(P) - 4 else [P]
    fit = []
    for sg in segs:
        for _ in range(2):                                               # refit without points over 3 mm off the line
            mu = sg.mean(0)
            e = np.linalg.svd(sg - mu)[2][0]
            res = np.abs((sg - mu) @ np.array([-e[1], e[0]]))
            if len(sg) > 6 and (res > 0.003).any() and (res <= 0.003).sum() >= 4:
                sg = sg[res <= 0.003]
        mu = sg.mean(0)
        e = np.linalg.svd(sg - mu)[2][0]
        pr = (sg - mu) @ e
        n = np.array([-e[1], e[0]])
        n = n if np.dot(n, mu - cam.c[:2]) > 0 else -n                   # pointing away from the camera
        fit.append(dict(n=len(sg), e=e, nrm=n, L=float(pr.max() - pr.min()), lo=mu + e * pr.min(), hi=mu + e * pr.max()))
    return P, fit


def measure(cam, blob, bbox):
    """Floor footprint, axis, length and height of one blob (the object stands on the floor)."""
    x0, y0, w, h = bbox
    H, W = blob.shape
    P, fit = bottom_edges(cam, blob, x0, x0 + w - 1)
    if P is None:
        return None
    ref = max(fit, key=lambda s: s['n'])
    whole = x0 > 0 and x0 + w < W and y0 + h < H                       # sides and bottom inside the image
    # height: top pixel over the bottom pixel's floor point, in the blob's middle columns
    us = np.arange(x0 + w // 4, x0 + w - w // 4 + 1)
    tops, bots = [], []
    for u in us:
        r = np.flatnonzero(blob[:, u])
        if len(r) and r[-1] < H - 1:
            tops.append((u, r[0] - 0.5))
            bots.append((u, r[-1] + 0.5))
    height = None
    if tops:
        xy = cam.floor(np.array(bots))
        ok = ~np.isnan(xy[:, 0])
        if ok.any():
            height = float(np.median(cam.height(np.array(tops)[ok], xy[ok])))
    # width in metres from the image: the blob's width in its lowest rows, times range over focal length
    ys = np.flatnonzero(blob.any(1))
    low = blob[ys[-1] - max(2, (ys[-1] - ys[0]) // 8):ys[-1] + 1]
    w_px = float(np.median(low.sum(1)))
    # its top out of the image: a box standing taller than the view is as wide there as low down; a thin thing of its
    # colour above it is not (a chair's dark leg behind a box lying end-on joined its blob at the top of the image:
    # taken for standing, LoadBox pushed the fallen box six times more, MuJoCo M1 seed 139)
    top_cut = y0 <= 0 and np.count_nonzero(blob[0]) >= 0.5 * w_px
    r = float(np.linalg.norm(P.mean(0) - cam.c[:2]))
    return dict(P=P, fit=fit, ref=ref, whole=whole, height=height, top_cut=top_cut, width_img=w_px * r / cam.K[0, 0])


NEAR = 1.0                        # m: within this the floor footprint is measured to about a centimetre


def classify(cls, g, cam):
    """Standing or lying, size checks, centre on the floor. None when the size rules out this colour's box (or tower).
    Only what can be measured at that range is checked: sideways sizes (from the image width) at any range, the floor
    footprint only within NEAR and with the whole blob in view (at 80 mm camera height one pixel row spans about a
    centimetre of floor at 1 m and four at 2 m)."""
    ref, fit = g['ref'], g['fit']
    ext = max(float(np.linalg.norm(g['P'].max(0) - g['P'].min(0))), max(s['L'] for s in fit))
    r = float(np.linalg.norm(g['P'].mean(0) - cam.c[:2]))
    floor_ok = g['whole'] and r < NEAR
    h = g['height']                                                      # with the top cut: only a lower bound
    tol = 0.03 + 0.03 * r                                                # height error grows with range
    tall = h is not None and h > (LENGTH[cls] + WIDTH) / 2      # nearer its height standing than lying (a box lying
    # seen end-on, as one pushed square to a face falls, measures 0.05-0.08 m with the top face going away and the
    # camera's pitch 2 deg off: MuJoCo, diagU endon_tilt.py; 0.08 took a tier-3 box for standing, LoadBox pushed it six
    # times more, M1 seed 139); a tier-1 box standing measures 0.083-0.146 there, its threshold stays 0.08
    standing = tall or (g['top_cut'] and cls != 'tower' and g['width_img'] < 0.09)
    uncertain = not floor_ok
    if cls == 'tower' or standing:
        H_ = LENGTH[cls]                                                 # its height standing (tower 150 mm)
        if not 0.03 <= g['width_img'] <= 0.095 or (floor_ok and not 0.035 <= ext <= 0.09) or (h is not None and h > H_ + tol + 0.02):
            return None                                                  # a chair leg, a bag, or taller than this colour's box
        if cls == 'tower' and h is not None and not g['top_cut'] and h < 0.15 - tol - 0.02:
            return None                                                  # the tower stands 150 mm: a low green thing is not it
        if h is not None and not g['top_cut'] and h < H_ - tol:
            uncertain = True                                             # shorter than it should be: hidden, or not what we think
        near = (ref['lo'] + ref['hi']) / 2
        xy = near + ref['nrm'] * (WIDTH / 2 if len(fit) == 1 else WIDTH / 2 * math.sqrt(2))
        # its faces: the near bottom edge seen over most columns is a face's (MuJoCo, 324 views 0.30-0.55 m ahead,
        # 0/+-40 mm off the line, faces -40..45 deg: 0.1-1.2 deg median off, 2 deg at most within 0.40 m, 10 at
        # 0.55): the push square to it (along its normal, away from the camera) tips the box straight over (fall.py:
        # within 20 deg of a face, 0.5 deg askew at most; near a corner 23-38 deg)
        face = math.atan2(ref['nrm'][1], ref['nrm'][0]) if cls != 'tower' and floor_ok else None
        return dict(standing=True, xy=xy, axis=None, face=face, length_m=round(ext, 3), height_m=None if h is None else round(h, 3),
                    uncertain=uncertain, range_m=round(r, 3))
    L = LENGTH[cls]
    if (h is not None and not 0.035 <= h <= 0.05 + tol) or g['width_img'] > L + 0.06:
        return None                                                      # a lying box stands 50 mm high and is no wider than long
    if floor_ok and (ext > L + 0.1 or ext < 0.035):
        return None                                                      # longer than this colour's box, or narrower than its end
    sides = [s for s in fit if s['L'] > 0.075]
    if sides:                                                            # a side is seen: the axis lies along it
        sd = max(sides, key=lambda s: s['L'])
        u, seen = sd['e'] / np.linalg.norm(sd['e']), sd['L']
        mid = (sd['lo'] + sd['hi']) / 2 + sd['nrm'] * (WIDTH / 2)
        if seen >= 0.85 * L or len(fit) == 1:
            xy = mid                                                     # the whole side (or all we have): its middle
        else:                                                            # part of the side: start from the corner it shares
            other = next(s for s in fit if s is not sd)
            corner = min((sd['lo'], sd['hi']), key=lambda q: min(np.linalg.norm(q - other['lo']), np.linalg.norm(q - other['hi'])))
            far = sd['hi'] if corner is sd['lo'] else sd['lo']
            v = (far - corner) / max(np.linalg.norm(far - corner), 1e-9)
            xy = corner + v * L / 2 + sd['nrm'] * (WIDTH / 2)
        if floor_ok and (seen > L * 1.2 or (len(fit) == 2 and seen < L * 0.75)):
            uncertain = True                                             # the length says another tier
    else:                                                                # only the end: the axis runs away from the camera
        u = ref['nrm']
        xy = (ref['lo'] + ref['hi']) / 2 + u * L / 2
        seen = ref['L']
        uncertain = True                                                 # a 50 mm square alone: a table leg's foot cut off
                                                                         # by its shading looks the same (one in 1000 views)
    return dict(standing=False, xy=xy, axis=u, length_m=round(seen, 3), height_m=None if h is None else round(h, 3),
                uncertain=uncertain, range_m=round(r, 3))


def detect_scaled(rgb, cam, scale=1.0, classes=CLASSES, min_px=MIN_PX):
    """detect() on the image shrunk by scale, the camera with it (bbox and px in the shrunk image's pixels; the
    smallest blob shrunk by scale^2): a Pi 4 takes ~5-8 x a PC core's 110 ms for a full 1280 x 960 frame, more than
    the skills' 3-4 looks a second leave; at 0.5, 28 ms on the PC core."""
    if scale == 1.0:
        return detect(rgb, cam, classes, min_px)
    small = cv2.resize(rgb, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    return detect(small, cam.scaled(scale), classes, max(1, int(round(min_px * scale * scale))))


def detect(rgb, cam, classes=CLASSES, min_px=MIN_PX):
    """Boxes and the tower in an RGB image, measured with cam (FloorCamera). See the module doc."""
    out = []
    for cls, mask in colour_masks(rgb, classes).items():
        n, lab, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), 8)
        for k in range(1, n):
            x0, y0, w, h, area = stats[k]
            if area < min_px:
                continue
            blob = lab == k
            g = measure(cam, blob, (x0, y0, w, h))
            if g is None:
                continue
            c = classify(cls, g, cam)
            if c is None:
                continue
            out.append(dict(cls=cls, **c, whole=g['whole'], px=int(area), bbox=[int(x0), int(y0), int(x0 + w - 1), int(y0 + h - 1)],
                            mask=blob))
    return out
