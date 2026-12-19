"""Compare the MuJoCo contact pieces with the exact CAD geometry.

For each module body with contact pieces, slice the exact CAD solids and the union of
the convex pieces at several heights, and measure in module-local mm:
  intrusion  = area covered by the pieces where the CAD has empty space
  loss       = area of CAD material not covered by any piece
  depth      = how far the intrusion reaches into the empty space (max distance from CAD)
Reported for the whole slice and for the passage/funnel window (|y| < 45 mm), where
boxes travel. Writes results/collision-fidelity.json and PNG section plots.
"""
from pathlib import Path
import json,sys
import numpy as np,trimesh
from shapely.geometry import Polygon,MultiPolygon
from shapely.ops import unary_union
import matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
sys.argv=[sys.argv[0]]
O=Path(__file__).resolve().parents[1];A=O/'model/assets';E=O/'results';E.mkdir(exist_ok=True)
src=(O/'source/export_sim_assets.py').read_text().split('bodies={};t0=time.time()')[0]
ns={'__file__':str(O/'source/export_sim_assets.py')};exec(src,ns)
B=json.loads((A/'bodies.json').read_text())
Z=[3,12,25,45,58,63]   # avoid slicing exactly on a face plane (base underside z10.1)

def section(mesh,z):
 s=mesh.section(plane_origin=[0,0,z],plane_normal=[0,0,1])
 if s is None:return Polygon()
 p,_=s.to_planar(to_2D=np.array([[1,0,0,0],[0,1,0,0],[0,0,1,-z],[0,0,0,1]]))
 return unary_union([g.buffer(0) for g in p.polygons_full]) if p.polygons_full else Polygon()

def hull_section(h,z):
 v=h.vertices;f=h.faces;pts=[]
 for a,b in ((0,1),(1,2),(2,0)):
  p=v[f[:,a]];q=v[f[:,b]];m=(p[:,2]-z)*(q[:,2]-z)<0
  t=(z-p[m,2])/(q[m,2]-p[m,2]);pts.append(p[m,:2]+t[:,None]*(q[m,:2]-p[m,:2]))
 pts=np.vstack(pts) if pts else np.zeros((0,2))
 return Polygon() if len(pts)<3 else MultiPolygon([Polygon(pts)]).convex_hull

rows=[];Q=ns['Q']
for tag,bd in B['bodies'].items():
 if not bd['collision']:continue
 org=np.array(bd['origin_m'])*1000
 cad=[]
 for n in bd['parts']:
  if Q[n]['role'] in ns['COLLIDE']:
   m=ns['mesh'](ns['brep'](n));m.apply_translation(-org);cad.append(m)
 cad=trimesh.util.concatenate(cad)
 hulls=[trimesh.load(A/p['file'],force='mesh') for p in bd['collision']]
 for h in hulls:h.apply_scale(1000)
 fig,axs=plt.subplots(1,len(Z),figsize=(4*len(Z),5))
 for ax,z in zip(axs,Z):
  zz=z-org[2]
  c=section(cad,zz);u=unary_union([hull_section(h,zz) for h in hulls])
  intr=u.difference(c.buffer(0.05));loss=c.difference(u.buffer(0.05))
  win=Polygon([(-50,-45),(250,-45),(250,45),(-50,45)]).intersection(Polygon([(-1e3,-1e3),(1e3,-1e3),(1e3,1e3),(-1e3,1e3)]))
  if bd['body']!='chassis':win=Polygon([(-1e3,-1e3),(1e3,-1e3),(1e3,1e3),(-1e3,1e3)])
  iw=intr.intersection(win)
  depth=0.0
  if not iw.is_empty:
   for g in getattr(iw,'geoms',[iw]):
    if g.area<0.05:continue
    for pt in list(g.exterior.coords)[::3]:
     from shapely.geometry import Point
     depth=max(depth,c.distance(Point(pt)) if not c.is_empty else 0)
  rows.append(dict(body=tag,z_mm=z,cad_area_mm2=round(c.area,1),intrusion_mm2=round(intr.area,1),intrusion_passage_mm2=round(iw.area,1),
   intrusion_max_depth_mm=round(depth,2),loss_mm2=round(loss.area,1)))
  for g,colr in ((c,'#4f7fb8'),(intr,'#d2493a'),(loss,'#e8a33d')):
   for p in getattr(g,'geoms',[g]):
    if p.is_empty or p.geom_type!='Polygon':continue
    x,y=p.exterior.xy;ax.fill(x,y,color=colr,alpha=.55 if colr!='#4f7fb8' else .35,lw=0)
  ax.set_title(f'{tag} z={z}');ax.set_aspect('equal');ax.set_xlim(-30,180 if bd['body']=='chassis' else 60);ax.set_ylim(-110,110 if bd['body']=='chassis' else 60)
  if bd['body']=='chassis':ax.axhspan(-40,40,color='#999',alpha=.08)
 fig.suptitle('blue = CAD section, red = contact pieces where CAD is empty, orange = CAD not covered');fig.tight_layout()
 fig.savefig(E/f'fidelity_{tag}.png',dpi=70);plt.close(fig)
 print(tag,[(r['z_mm'],r['intrusion_passage_mm2'],r['intrusion_max_depth_mm']) for r in rows if r['body']==tag],flush=True)
(E/'collision-fidelity.json').write_text(json.dumps(dict(source_step_sha256=B['source_step_sha256'],coacd_threshold=B['coacd_threshold'],rows=rows),indent=1))
