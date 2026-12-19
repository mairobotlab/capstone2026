"""Preliminary rectangular packing; not a sliced printer project.
Fixed scale1.0, wide-face candidate orientations. Supports/brim not generated.
Each robot's parts go on as few BED x BED plates as possible (first fit, largest part first).
"""
from pathlib import Path
import json,random,math
O=Path(__file__).resolve().parents[1];R=O.parent/'cad';M=json.loads((R/'print-manifest.json').read_text())
GAP=8;EDGE=5;BED=220     # printer bed, mm (square)

def dims(p):
 x,y,z=p['size_mm'];n=p['name']
 if 'upper_base' in n:return [x,y,z],'roof underside down (flat)'
 if '_lower_' in n:return [x,z,y],'inner passage wall down; funnel and docking-guide slopes need support'
 if 'gate_flap' in n:return [y,z,x],'flap flat'
 if 'gate_hinge' in n:return [x,y,z],'spine bottom face down; journal ends need a little support'
 if 'direct_hook' in n:return [x,z,y],'hook side face down (candidate)'
 return [x,y,z],'exported axes (candidate; upper-deck underside requires support)'

def pack(rects,bed):
 free=[(EDGE,EDGE,bed-2*EDGE+GAP,bed-2*EDGE+GAP)];placed=[]
 for n,w,h in rects:
  candidates=[]
  for i,(x,y,fw,fh) in enumerate(free):
   for rot,(a,b) in enumerate([(w+GAP,h+GAP),(h+GAP,w+GAP)]):
    if a<=fw+1e-6 and b<=fh+1e-6:candidates.append(((min(fw-a,fh-b),max(fw-a,fh-b)),x,y,a,b,rot))
  if not candidates:return None
  _,px,py,pw,ph,rot=min(candidates);placed.append(dict(part=n,xy_mm=[px,py],size_xy_mm=[pw-GAP,ph-GAP],rotate_z_90=bool(rot)))
  new=[]
  for x,y,wf,hf in free:
   if px>=x+wf or px+pw<=x or py>=y+hf or py+ph<=y:new.append((x,y,wf,hf));continue
   if px>x:new.append((x,y,px-x,hf))
   if px+pw<x+wf:new.append((px+pw,y,x+wf-px-pw,hf))
   if py>y:new.append((x,y,wf,py-y))
   if py+ph<y+hf:new.append((x,py+ph,wf,y+hf-py-ph))
  free=[]
  for i,a in enumerate(new):
   if a[2]<1e-6 or a[3]<1e-6:continue
   if any(i!=j and a[0]>=b[0]-1e-6 and a[1]>=b[1]-1e-6 and a[0]+a[2]<=b[0]+b[2]+1e-6 and a[1]+a[3]<=b[1]+b[3]+1e-6 and (a!=b or j<i) for j,b in enumerate(new)):continue
   free.append(a)
 return placed
def fit(rr,bed):
 rng=random.Random(36);orders=[sorted(rr,key=lambda a:a[1]*a[2],reverse=True),sorted(rr,key=lambda a:max(a[1:]),reverse=True)]
 for _ in range(500):r=rr[:];rng.shuffle(r);orders.append(r)
 return next((p for o in orders if (p:=pack(o,bed))),None)

out=[]
for mod in ['HEAD','CHEST','ABDOMEN']:
 parts=[p for p in M['files'] if p['module']==mod];rr=[(p['name'],*dims(p)[0][:2]) for p in parts];plates=[]
 for part in sorted(rr,key=lambda a:a[1]*a[2],reverse=True):
  assert fit([part],BED),(part,'does not fit the bed')
  for pl in plates:
   if fit(pl+[part],BED):pl.append(part);break
  else:plates.append([part])
 rows=[]
 for pl in plates:
  placements=fit(pl,BED)
  for p in placements:assert max(p['xy_mm'][i]+p['size_xy_mm'][i] for i in [0,1])<=BED-EDGE+1e-5
  rows.append(dict(placements=placements))
 out.append(dict(module=mod,parts=len(parts),candidates=[dict(name=p['name'],size_mm=dims(p)[0],orientation=dims(p)[1]) for p in parts],square_plate_mm=BED,plates=rows))
report=dict(source_step_sha256=M['source_step_sha256'],square_plate_mm=BED,printer=None,nozzle=None,material=None,slicer=None,sliced=False,scale=1,part_gap_mm=GAP,edge_margin_mm=EDGE,scope='Candidate rectangular packing only; no layout found is not an impossibility proof. Bed exclusion zones, supports, brim and print orientation qualification remain pending.',modules=out)
(O/'layout/preliminary-fit.json').write_text(json.dumps(report,indent=2));print([(m['module'],[[p['part'] for p in r['placements']] for r in m['plates']]) for m in out])
