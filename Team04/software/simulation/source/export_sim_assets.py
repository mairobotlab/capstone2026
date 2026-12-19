"""MASCOT CAD -> MuJoCo assets.

Reads the hash-checked BREP cache (cad/cache, from cad/source/unpack_step.py) and cad/verification/mass-budget.json, groups every
part into the rigid body it moves with (chassis, gate, hook, wheel L/R), and writes
in each body's own frame, in metres:
  model/assets/<MODULE>_<body>_visual.stl          all parts of the body, for display
  model/assets/<MODULE>_<body>_col<i>.stl          convex pieces for contact (CoACD)
  model/assets/bodies.json                         mass, CoM, full inertia, joint frames
Only parts that can touch the floor, a box or another module get collision pieces.
"""
from pathlib import Path
import json,hashlib,sys,time
import numpy as np,trimesh,coacd
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Shape
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
import tempfile
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp

O=Path(__file__).resolve().parents[1];R=O.parent.parent/'hardware/cad'
sys.path.insert(0,str(R/'source'));import cadlib as BR
M=json.loads((R/'model-index.json').read_text());Q=M['parts'];SHA=M['source_step_sha256']
assert hashlib.sha256((R/'MASCOT.step').read_bytes()).hexdigest()==SHA
MB=json.loads((R/'verification/mass-budget.json').read_text());assert MB['source_step_sha256']==SHA
OUT=O/'model/assets';OUT.mkdir(parents=True,exist_ok=True);TMP=Path(tempfile.mkdtemp())
MODS={'HEAD':0,'CHEST':150,'ABDOMEN':300}
GATE={'gate','gate_wheel','gate_horn_fastener'};HOOK={'hook','servo_wheel','horn_fastener'}
# Joint frames in module-local mm (from audit_r36.py / viewer motion definitions)
HOOK_PIVOT=(132,0,88);GATE_X={'HEAD':36.5,'ABDOMEN':135};GATE_Z=60;AXLE=(75,30)
COLLIDE={'lower_base','upper_base','lidar','catch','gate','hook'}   # everything else is visual only
HOOK_THRESH=0.005   # the hook meets the catch sleeve with 0.39 mm radial gap: decompose finer
# Docking guides (R31 geometry, unchanged since): rod on the rear of HEAD/CHEST, socket on the
# front of CHEST/ABDOMEN, both at y=+-58, z=43. Radial gap 0.15 mm cannot survive convex
# decomposition, so the zone is cut from the rails' contact mesh and replaced by exact primitives.
def dock_zones(mod,x0):
 z=[]
 for sy in (1,-1):
  if mod!='ABDOMEN':z.append(('rod',sy,(x0+137.9,x0+171.0,sy*58-7.1,sy*58+7.1,13.8,50.1)))
  if mod!='HEAD':z.append(('socket',sy,(x0-0.1,x0+24.1,sy*58-11.6,sy*58+11.6,13.8,53.5)))   # slot + R36H entry collar
 return z
def dock_primitives(kind,sy):
 """Module-local mm. box: centre, half sizes, xyaxes. cyl: centre, radius, half length, axis x."""
 P=[];yc=sy*58.0;zc=43.0
 if kind=='rod':
  P.append(dict(type='box',pos=[144,yc,28.45],size=[6,7,14.55]))
  P.append(dict(type='cylinder',pos=[144,yc,zc],size=[7,6],axis='x'))
  P.append(dict(type='cylinder',pos=[158.95,yc,zc],size=[4,9.05],axis='x'))
  P.append(dict(type='cylinder',pos=[169,yc,zc],size=[3,1],axis='x'))      # 2 mm tip cone r4->2, mean radius
 else:   # socket = vertical slot 8.8 x 13 from x 5.5 (R36F slot); R36H entry: 20 x 17.7 at the front face, collar to |y-58| 11.5
  H=13.0;hw=4.4;hh=H/2;t=1.4;D=5.5;W=10.0;WH=8.85;C=11.5
  P.append(dict(type='box',pos=[12,yc,(13.9+zc-hh)/2-0.001],size=[12,7,(zc-hh-13.9)/2]))
  for s in (1,-1):
   P.append(dict(type='box',pos=[(D+24)/2,yc+s*(hw+t),zc],size=[(24-D)/2,t,hh+2*t]))                      # slot side walls
   P.append(dict(type='box',pos=[(D+24)/2,yc,zc+s*(hh+t)],size=[(24-D)/2,hw+2*t,t]))                      # slot top / bottom
   a=np.array([0,yc+s*W,zc]);b=np.array([D,yc+s*hw,zc]);g=(b-a)/np.linalg.norm(b-a);n=np.array([-g[1],g[0],0]);n=n if n[1]*s>0 else -n
   P.append(dict(type='box',pos=((a+b)/2+n*t).tolist(),size=[float(np.linalg.norm(b-a)/2),WH+t,t],xyaxes=[*g.tolist(),0,0,1]))   # entry sides
   a=np.array([0,yc,zc+s*WH]);b=np.array([D,yc,zc+s*hh]);g=(b-a)/np.linalg.norm(b-a);n=np.array([-g[2],0,g[0]]);n=n if n[2]*s>0 else -n
   P.append(dict(type='box',pos=((a+b)/2+n*t).tolist(),size=[float(np.linalg.norm(b-a)/2),W+t,t],xyaxes=[*g.tolist(),0,1,0]))   # entry top / bottom
   P.append(dict(type='box',pos=[0.75,yc+s*(W+C)/2,zc],size=[0.75,(C-W)/2,WH+C-W]))                        # collar face beside the entry
   P.append(dict(type='box',pos=[0.75,yc,zc+s*(WH+(C-W)/2)],size=[0.75,C,(C-W)/2]))                        # collar face above / below
 return P
THRESH=float(sys.argv[1]) if len(sys.argv)>1 and not sys.argv[1].startswith('-') else 0.02;VIS_FACES=150000
VISUAL_ONLY='--visual-only' in sys.argv  # keep existing contact pieces, rebuild display meshes only
ONLY=next((a.split('=',1)[1].split(',') for a in sys.argv if a.startswith('--only=')),None)   # rebuild the contact pieces of these parts only
OLD=json.loads((OUT/'bodies.json').read_text()) if VISUAL_ONLY or ONLY else None

def brep(n):
 s=TopoDS_Shape();assert BRepTools.Read_s(s,str(R/'cache'/(n+'.brep')),BRep_Builder());return s
def mesh(s,tol=0.08,strict=False):
 BRepMesh_IncrementalMesh(s,tol,False,0.3,True);w=StlAPI_Writer();w.ASCIIMode=False
 f=TMP/'part.stl';assert w.Write(s,str(f));m=trimesh.load(f,force='mesh',process=True)
 # OCC leaves 1e-6 mm slivers on a few seams; welding at 1 um closes them without changing volume.
 m.merge_vertices(digits_vertex=3);m.update_faces(m.nondegenerate_faces());m.update_faces(m.unique_faces())
 if strict and not(m.is_watertight and m.is_winding_consistent):
  if tol>0.02:return mesh(s,tol*0.6,strict)   # a seam left open at this tolerance; retessellate finer
  raise AssertionError('contact mesh not watertight')
 return m
def plug_joints(mod,s):
 """Gate flap / hinge contact mesh with the joint screws' holes (countersink, clearance hole, nut
 pocket) filled, as the screws and nuts fill them. Left open, CoACD cuts the 3 mm flap into sub-mm
 slivers along the holes, down to the flap's edge, and a box corner pushes through them."""
 b=BR.bounds(s)
 for k,q in Q.items():
  if q['module']==mod and '_gate_joint_M3' in k:
   x0,y0,z0,x1,y1,z1=q['bounds_mm'];s=BR.fuse(s,BR.common(BR.cylx(x0,(y0+y1)/2,(z0+z1)/2,(y1-y0)/2+0.1,x1-x0),BR.box(b[0],b[3],b[1],b[4],b[2],b[5])))
 return s
def display(n,m):
 """Display mesh. Printed parts: the exact 0.08 mm tessellation (no decimation, so 2 mm
 walls and the entry funnel stay intact). Detailed purchased parts and hardware: convex
 hull proxy, display only."""
 if Q[n]['kind']=='PRINT':return m
 return m.convex_hull if len(m.faces)>400 else m
def inertia(s,mass_g):
 g=GProp_GProps();BRepGProp.VolumeProperties_s(s,g);v=g.Mass();c=g.CentreOfMass();I=g.MatrixOfInertia()
 k=mass_g/1000/v*1e-6  # (kg/mm^3)*(mm^5) -> kg m^2
 return np.array([c.X(),c.Y(),c.Z()]),np.array([[I.Value(i,j) for j in (1,2,3)] for i in (1,2,3)])*k

bodies={};t0=time.time()
for mod,x0 in MODS.items():
 rows={r['part']:r for r in MB['modules'][mod]['parts']}
 groups={}
 for n,q in Q.items():
  if q['module']!=mod or q['kind']=='RESERVE':continue
  r=q['role'];b='gate' if r in GATE else 'hook' if r in HOOK else ('wheel_L' if q['bounds_mm'][1]>0 else 'wheel_R') if r=='wheel' else 'chassis'
  groups.setdefault(b,[]).append(n)
 for b,names in groups.items():
  if b=='chassis':origin=np.array([x0,0,0.])
  elif b=='gate':origin=np.array([x0+GATE_X[mod],0,GATE_Z])
  elif b=='hook':origin=np.array([x0+HOOK_PIVOT[0],HOOK_PIVOT[1],HOOK_PIVOT[2]])
  else:origin=np.array([x0+AXLE[0],102.5 if b=='wheel_L' else -102.5,AXLE[1]])
  tot=0;mom=np.zeros(3);parts=[];vis=[];col=[]
  for n in names:
   s=brep(n);mg=rows[n]['mass_g'] if n in rows else 0
   if mg>0:
    c,I=inertia(s,mg);parts.append((mg/1000,(c-origin)/1000,I));tot+=mg/1000;mom+=mg/1000*(c-origin)/1000
   m=mesh(s,strict=Q[n]['kind']=='PRINT' and Q[n]['role'] in COLLIDE);m.apply_translation(-origin)
   vis.append(display(n,m))
   if Q[n]['role'] in COLLIDE and not VISUAL_ONLY and (ONLY is None or n in ONLY):
    if Q[n]['role']=='lower_base':
     zs=[z for z in dock_zones(mod,x0) if (z[1]>0)==(Q[n]['bounds_mm'][1]>0)]
     if zs:
      sc=s
      for _,_,bx in zs:sc=BR.cut(sc,BR.box(*bx))
      print(f'{mod}_{b}',n,'dock zones removed from contact mesh: %.0f mm3'%(BR.volume(s)-BR.volume(sc)),[k for k,_,_ in zs],flush=True)
      mc=mesh(sc,strict=True);mc.apply_translation(-origin);col.append((n,mc));continue
    if Q[n]['role']=='gate' and Q[n]['kind']=='PRINT':
     mc=mesh(plug_joints(mod,s),strict=True);mc.apply_translation(-origin);col.append((n,mc));continue
    col.append((n,m))
  com=mom/tot;J=np.zeros((3,3))
  for m_,c,I in parts:
   d=c-com;J+=I+m_*(np.dot(d,d)*np.eye(3)-np.outer(d,d))
  tag=f'{mod}_{b}';vm=trimesh.util.concatenate(vis);vm.apply_scale(1e-3)
  assert len(vm.faces)<VIS_FACES,(tag,len(vm.faces))   # no decimation: it collapses the 2 mm printed walls
  vm.export(OUT/f'{tag}_visual.stl')
  pieces=[p for p in OLD['bodies'][tag]['collision'] if p['part'] not in ONLY] if ONLY else []
  for n,m in col:
   if b.startswith('wheel'):continue
   if Q[n]['kind']!='PRINT':hulls=[(m.convex_hull.vertices,m.convex_hull.faces)]  # C1 body, catch hardware: compact, use hull
   else:
    cm=coacd.Mesh(m.vertices,m.faces)
    hulls=coacd.run_coacd(cm,threshold=HOOK_THRESH if Q[n]['role']=='hook' else THRESH,preprocess_mode='off',max_convex_hull=-1,seed=1)
   for i,(hv,hf) in enumerate(hulls):
    h=trimesh.Trimesh(hv,hf);h.apply_scale(1e-3);f=f'{tag}_col{len(pieces)}.stl' if not ONLY else f'{tag}_{n}_col{i}.stl';h.export(OUT/f);pieces.append(dict(file=f,part=n))
   print(tag,n,len(hulls),'hulls',round(time.time()-t0),'s',flush=True)
  if VISUAL_ONLY:pieces=OLD['bodies'][tag]['collision']
  prims=[p for k,sy,_ in dock_zones(mod,x0) for p in dock_primitives(k,sy)] if b=='chassis' else []
  bodies[tag]=dict(module=mod,body=b,origin_m=(origin/1000).tolist(),mass_kg=tot,com_m=com.tolist(),
   fullinertia=[J[0,0],J[1,1],J[2,2],J[0,1],J[0,2],J[1,2]],parts=names,collision=pieces,primitives_mm=prims,visual=f'{tag}_visual.stl')
wheels={}
for mod,x0 in MODS.items():
 b=Q[mod+'_wheel_OEM_1']['bounds_mm'];wheels[mod]=dict(radius_m=(b[5]-b[2])/2000,half_width_m=(b[4]-b[1])/2000)
(OUT/'bodies.json').write_text(json.dumps(dict(source_step_sha256=SHA,coacd_threshold=THRESH,wheels=wheels,
 joints=dict(hook_pivot_mm=HOOK_PIVOT,gate_x_mm=GATE_X,gate_z_mm=GATE_Z,axle_xz_mm=AXLE),bodies=bodies),indent=1))
used={p['file'] for bd in bodies.values() for p in bd['collision']}
for f in OUT.glob('*_col*.stl'):
 if f.name not in used:f.unlink()      # pieces of an earlier export that nothing uses any more
print('done',round(time.time()-t0),'s')
