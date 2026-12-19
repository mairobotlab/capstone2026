"""Is the caption's subject in the main view? For each mission scene (name[:simT,simT,...]): every 2nd video frame,
the subject's modules projected into the picture; cuts and shot lengths; PNG frames at the given sim times."""
import sys
sys.path.insert(0, '/home/leesg17/Github/MASCOT/research/video_1215')
import numpy as np
import scene_video as S
PNG = S.ROOT / 'runs/video_1215/png/v6'
for arg in sys.argv[1:]:
    name, _, at = arg.partition(':')
    number, trial, accent, make = S.SCENES[name]
    prefix, row = S.pick(trial)
    c = S.Clip(prefix, accent)
    row['title'], row['number'] = S.MISSION_TITLE[number], number
    s = make(c, row)
    ts = s.times()
    h0 = int(s.hold0 * S.FPS)
    box = (70, 200, S.W - 560, S.H - S.STRIP - 40)
    bad, prev, cuts, maxpan, far = [], None, [], 0.0, []
    for i in range(h0, len(ts), 2):
        t = float(ts[i])
        cam = s.cam(t)
        far.append(cam[3])
        c.at(t)
        if not s.who(t):                                 # the closing zone shot: no module subject, checked by eye
            prev = cam
            continue
        P = np.array([c.point(r.upper(), (0.075, 0.0, 0.06)) for r in s.who(t)])
        p = S.project(P, cam)
        out_px = np.maximum.reduce([box[0] - p[:, 0], p[:, 0] - box[2], box[1] - p[:, 1], p[:, 1] - (S.H - S.STRIP)]).max()
        if out_px > 0:
            k = max((j for j, st in enumerate(s.steps) if st[0] <= t + 1e-9), default=0)
            bad.append((round(i / S.FPS, 2), round(t, 1), int(out_px), s.steps[k][1][:70]))
        if prev is not None:
            d = float(np.linalg.norm(np.array(cam[:3]) - np.array(prev[:3])))
            if d > 0.25:
                cuts.append(i / S.FPS)
            else:
                maxpan = max(maxpan, d)
        prev = cam
    shots = np.diff([h0 / S.FPS] + cuts + [len(ts) / S.FPS])
    print(f'{name}: {len(ts) / S.FPS:.1f} s video, {len(s.steps)} captions, subject outside the picture in {len(bad)} of '
          f'{(len(ts) - h0) // 2} frames, {len(cuts)} cuts, shots min {shots.min():.1f} s median {np.median(shots):.1f} s, '
          f'largest move in 2 frames without a cut {maxpan:.3f} m, camera distance max {max(far):.1f} m, > 4.5 m in {np.mean(np.array(far) > 4.5):.1%}', flush=True)
    for b in bad[:30]:
        print('   ', b)
    wide = {}
    for i in range(h0, len(ts), 2):
        t = float(ts[i])
        if s.cam(t)[3] > 4.5:
            k = max((j for j, st in enumerate(s.steps) if st[0] <= t + 1e-9), default=0)
            wide[s.steps[k][1][:60]] = wide.get(s.steps[k][1][:60], 0) + 1
    print('   wide (> 4.5 m) frames by caption:', sorted(wide.items(), key=lambda x: -x[1])[:12])
    miss = []
    for e in row['events']:
        if e['what'] == 'inspect' and e.get('ok') and e.get('kind') == 'box' and e.get('xy'):
            i = c.index(e['t'])
            w = np.array(s.to_world[e.get('set', 0)](e['xy']))
            miss.append(float(np.linalg.norm(c.bq[i, :, :2] - w, axis=1).min()))
    print(f'   named boxes: {len(miss)}, world box nearest the mapped point: median {np.median(miss):.3f} m, max {max(miss):.3f} m')
    for T in filter(None, at.split(',')):
        n = int(T[1:]) if T.startswith('i') else min(h0 + int(np.searchsorted(ts[h0:], float(T))), len(ts) - 1)
        out = PNG / f'check_{name}_{T}.png'
        s.frame(float(ts[n]), n).save(out)
        print(f'   {out.name}: frame {n} ({n / S.FPS:.1f} s video), t = {ts[n]:.1f}', flush=True)
