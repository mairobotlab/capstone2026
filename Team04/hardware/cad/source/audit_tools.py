from pathlib import Path
import sys,json,hashlib
O=Path(__file__).resolve().parents[1]
import cadlib as B
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Shape
M=json.loads((O/'model-index.json').read_text());Q=M['parts'];P={}
assert hashlib.sha256((O/'MASCOT.step').read_bytes()).hexdigest()==M['source_step_sha256']
for n,q in Q.items():
 s=TopoDS_Shape();assert BRepTools.Read_s(s,str(O/'cache'/(n+'.brep')),BRep_Builder());P[n]=s
def hits(s,nn):
 bb=B.bounds(s);out=[]
 for n in nn:
  b=Q[n]['bounds_mm']
  if not all(min(bb[i+3],b[i+3])-max(bb[i],b[i])>1e-5 for i in range(3)):continue
  v=B.common_volume(s,P[n])
  if v is None or v>1e-3:out.append(dict(part=n,volume_mm3=v))
 return out
physical=[n for n in P if Q[n]['kind']!='RESERVE'];rows=[]
for m,x in [('HEAD',0),('CHEST',150),('ABDOMEN',300)]:
 local=[n for n in physical if Q[n]['module']==m]
 for n in local:
  q=Q[n];bb=q['bounds_mm'];cx=(bb[0]+bb[3])/2;cy=(bb[1]+bb[4])/2
  if (q['role']=='pi_fastener' and 'top_M2p5x12' in n) or (q['role']=='driver_fastener' and 'M2p5x12' in n):
   sh=B.cylz(cx,cy,bb[5]+.05,2.5,60);rows.append(dict(operation='vertical5mm_bit',module=m,fastener=n,hits=hits(sh,[a for a in local if a!=n])))
  if q['role']=='lidar_mount_bottom':
   # A 4mm bit approaches through the empty open-floor passage.
   sh=B.cylz(cx,cy,4,2,59.9);rows.append(dict(operation='C1_from_open_floor',module=m,fastener=n,hits=hits(sh,[a for a in local if a!=n and Q[a]['role'] not in ['gate','gate_wheel','gate_horn_fastener']])))
  if q['role']=='lidar_mount_top':
   sh=B.cylz(cx,cy,bb[5]+.05,2,70);rows.append(dict(operation='lidar_top_plate_top_bit',module=m,fastener=n,hits=hits(sh,[a for a in local if a!=n])))
  if '_gate_joint_' in n:
   # Gate closed, flap on the hinge. Screw: 5 mm hex-key bit on the flap's outer face. Nut: slides
   # out of its pocket in the spine's inner face into the passage (inner side +x HEAD, -x ABDOMEN).
   s=1 if m=='HEAD' else -1;joint=[a for a in local if '_gate_joint_' in a]
   if '_M3x8_csk_' in n:
    sh=B.cylx(bb[0]-60.05 if s>0 else bb[3]+.05,cy,(bb[2]+bb[5])/2,2.5,60)
    rows.append(dict(operation='gate_joint_screw_hex_key_outside',module=m,fastener=n,hits=hits(sh,[a for a in local if a!=n])))
   else:
    for d in (0,2,5,10,20,30):
     rows.append(dict(operation='gate_joint_nut_into_pocket_from_passage',module=m,nut=n,offset=[s*d,0,0],hits=hits(B.move(P[n],dx=s*d),[a for a in local if a not in joint])))
  if q['role']=='pi_fastener' and 'side_nut' in n:
   by=cy
   offsets=([(0,-9.5,-2.6),(0,-6,-2.6),(0,-3,-2.6),(0,0,-2.6),(0,0,-1),(0,0,0)] if by<60 else [(0,16,0),(0,12,0),(0,8,0),(0,4,0),(0,0,0)])
   for dx,dy,dz in offsets:
    rows.append(dict(operation='Pi_nut_side_then_lift',module=m,nut=n,offset=[dx,dy,dz],hits=hits(B.move(P[n],dx=dx,dy=dy,dz=dz),[m+'_lower_L',m+'_lower_R',m+'_upper_base'])))
 # Cap service: common plate electronics disconnected/removed when above cap.
 for sy in [-1,1]:
  for xx in [63,87]:
   sh=B.cylz(x+xx,sy*90.5,42.6,2.5,100)
   exclude={'pi4','pi4_connector','pcb_spacer','pi_fastener'} if sy>0 else {'battery'}
   rows.append(dict(operation='motor_cap_bit_after_Pi_or_battery_removed',module=m,xy=[x+xx,sy*90.5],hits=hits(sh,[a for a in local if Q[a]['role'] not in exclude])))
d=dict(source_step_sha256=M['source_step_sha256'],checks=len(rows),failures=sum(bool(r['hits']) for r in rows),rows=rows,scope='Nominal straight bit/slot probes. Module detached. Does not qualify driver handle/hand ergonomics or supplier-unbound horn screws.')
(O/'verification/tool-access.json').write_text(json.dumps(d,indent=2));print('tool probes',d['checks'],'failures',d['failures'])
