"""The last frames of a mission video: endshot.py SCENE (one scene per process)."""
import sys
sys.path.insert(0, '/home/leesg17/Github/MASCOT/research/video_1215')
import scene_video as S
name = sys.argv[1]
number, trial, accent, make = S.SCENES[name]
prefix, row = S.pick(trial)
c = S.Clip(prefix, accent)
row['title'], row['number'] = S.MISSION_TITLE[number], number
s = make(c, row)
ts = s.times()
print(name, 'frames', len(ts), 't_end', s.t_end, flush=True)
for off in (1, len(ts)):
    n = len(ts) - off
    out = S.ROOT / f'runs/video_1215/png/v6/end_{number}_{off:03d}.png'
    s.frame(float(ts[n]), n).save(out)
    print(f'  {out.name}: frame {n}, t = {ts[n]:.2f}, cam = {tuple(round(x, 2) for x in s.cam(float(ts[n]))[:4])}', flush=True)
