"""R36-specific assembly and contact tests, not a strength or electronics release."""
from pathlib import Path
import sys,json,hashlib,itertools
O=Path(__file__).resolve().parents[1];import cadlib as B
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Shape
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
M=json.loads((O/'model-index.json').read_text());Q=M['parts'];SHA=M['source_step_sha256'];P={};BB={}
assert hashlib.sha256((O/'MASCOT.step').read_bytes()).hexdigest()==SHA
for n,q in Q.items():
 s=TopoDS_Shape();assert BRepTools.Read_s(s,str(O/'cache'/(n+'.brep')),BRep_Builder());P[n]=s;BB[id(s)]=(s,q['bounds_mm'])
def bounds(s):
 if id(s) not in BB:BB[id(s)]=(s,B.bounds(s))
 return BB[id(s)][1]
physical=[n for n in Q if Q[n]['kind']!='RESERVE']
def common(a,b):
 op=BRepAlgoAPI_Common(a,b);op.Build();assert op.IsDone();return op.Shape()
def hits(s,nn):
 bb=bounds(s);out=[]
 for n in nn:
  t=P[n];b=bounds(t)
  if not all(min(bb[i+3],b[i+3])-max(bb[i],b[i])>1e-5 for i in range(3)):continue
  v=B.common_volume(s,t)
  if v is None or v>1e-3:out.append(dict(part=n,volume_mm3=v))
 return out
def write(name,d):
 (O/'verification'/name).write_text(json.dumps(dict(source_step_sha256=SHA,physical_test=False,**d),indent=2));print(name,flush=True)
mods={'HEAD':0,'CHEST':150,'ABDOMEN':300};tools=[];lifts=[];contacts=[];floors=[];keys=[]
lower_roles={'lower_base','motor','motor_cap','motor_cap_fastener','wheel','gate','servo','gate_wheel','gate_horn_fastener','gate_mount_fastener','gate_bearing_fastener'}
for m,x in mods.items():
 local=[n for n in physical if Q[n]['module']==m];lower=[n for n in local if Q[n]['role'] in lower_roles]
 upper=[n for n in local if n not in lower and Q[n]['role'] not in ('structure_lower_bolt','structure_lower_washer')]
 for n in local:
  q=Q[n];b=q['bounds_mm'];cx=(b[0]+b[3])/2;cy=(b[1]+b[4])/2
  if q['role']=='structure_lower_bolt':
   probe=B.cylz(cx,cy,-35,2,41.5)
   tools.append(dict(module=m,fastener=n,operation='underside bit, robot supported above bench, lower bolt removed',hits=hits(probe,[p for p in local if p!=n])))
  if q['role']=='structure_upper_bolt':
   probe=B.cylz(cx,cy,b[5]+.05,2,60)
   bench=[p for p in local if Q[p]['role'] in ['upper_base','structure_standoff','structure_upper_bolt','structure_upper_washer'] and p!=n]
   tools.append(dict(module=m,fastener=n,operation='top bit before equipment installation, roof on bench',hits=hits(probe,bench)))
 for dz in [0,.1,.2,.5,1,2,3,5,10,25,50,70]:
  bad=[]
  for n in upper:
   hh=hits(B.move(P[n],dz=dz),lower)
   if hh:bad.append(dict(moving=n,hits=hh))
  lifts.append(dict(module=m,delta_z_mm=dz,hits=bad))
  write('roof-lift-progress.json',dict(rows=lifts,complete=False))
 for side in ['L','R']:
  n=m+'_lower_'+side;roof=m+'_upper_base'
  intersection=common(P[n],P[roof]);volume=B.volume(intersection)
  # OCCT solid Common omits zero-volume face contact. Measure infinitesimal
  # penetration at two steps; convergence distinguishes broad bearing faces.
  estimates=[B.common_volume(P[n],B.move(P[roof],dz=-eps))/eps for eps in [.01,.001]]
  area=estimates[-1]
  assert abs(estimates[0]-estimates[1])<1,estimates
  contacts.append(dict(module=m,side=side,contact_area_mm2=area,area_method='virtual penetration volume / dz, convergence .01/.001mm',area_estimates_mm2=estimates,overlap_volume_mm3=volume,pass_=area>1 and volume<1e-3))
  wall=common(P[n],B.box(x-.1,x+170.1,-50,50,-.1,9))
  floors.append(dict(module=m,side=side,wall_min_z_mm=B.bounds(wall)[2],rail_min_z_mm=Q[n]['bounds_mm'][2],base_z_mm=[10.1,14],wheel_axis_z_mm=30))
  # Translation would interpenetrate the indexing tabs; this tests geometric
  # restraint only. 0.2mm clearance is a design value, not a print tolerance.
  for dy in [-.5,.5]:
   v=B.common_volume(B.move(P[roof],dy=dy),P[n]);keys.append(dict(module=m,side=side,roof_y_offset_mm=dy,volume_mm3=v,restraint_seen=v is not None and v>.001))
write('structure-tool-access.json',dict(checks=len(tools),failures=sum(bool(r['hits']) for r in tools),rows=tools))
write('roof-lift.json',dict(checks=len(lifts),failures=sum(bool(r['hits']) for r in lifts),rows=lifts,
    procedure='Undock, power off, disconnect motor/encoder/gate leads, support upper deck, remove 6 lower bolts. Lift roof/electronics/columns as one unit. Gate mechanisms and drive remain lower.',
    scope='Nominal vertical sample positions; actual cable disconnect and hand ergonomics unqualified.'))
write('wall-bearing-and-keys.json',dict(contacts=contacts,location_key_checks=keys,
    contact_pass=all(r['pass_'] for r in contacts),key_restraint_pass=all(r['restraint_seen'] for r in keys),
    note='Face contact supports a load path. No preload distribution, FDM tolerance, impact rating or material strength certification.'))
write('floor-clearance.json',dict(rows=floors,wall_clearance_pass=all(abs(r['wall_min_z_mm']-7)<1e-5 for r in floors),base_elevation_changed=False,
    note='R36F: passage walls, funnel and gate flaps end at z7; the rail minimum (z0.5) is the rocker skid tip (two per rail since R36G).'))
gate=B.fuse(P['HEAD_gate_flap'],P['HEAD_gate_hinge']);stop=[]
for angle in [0,30,60,75,85,89,89.9,90,90.1,90.5,91,95]:
 hh=hits(B.rot(gate,(36.5,0,60),(0,1,0),angle),['HEAD_lower_L','HEAD_lower_R','HEAD_upper_base'])
 stop.append(dict(angle_deg=angle,hits=hh,pass_=bool(hh) if angle>90 else not hh))
# closed-side stop: turning inward past closed, the hinge spine meets the roof within 2 deg
inward=[]
for m,ax,s in (('HEAD',36.5,1),('ABDOMEN',435,-1)):
 g=B.fuse(P[f'{m}_gate_flap'],P[f'{m}_gate_hinge'])
 for angle in [0.5,1,2,3]:
  hh=hits(B.rot(g,(ax,0,60),(0,1,0),-s*angle),[f'{m}_lower_L',f'{m}_lower_R',f'{m}_upper_base'])
  inward.append(dict(module=m,inward_deg=angle,hits=hh,pass_=(any(h['part']==f'{m}_upper_base' for h in hh) if angle>=2 else not hh)))
write('flat-gate-stop.json',dict(rows=stop,inward_stop=inward,checks=len(stop)+len(inward),pass_=all(r['pass_'] for r in stop+inward),contact_height_approx_mm=60,return_removed=True,tipping_qualified=False))
write('roof-lift-progress.json',dict(rows=lifts,complete=True))
print('R36-specific checks complete')
