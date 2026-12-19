"""Audit generated R36 BREP, including adverse cargo and camera cases."""
from pathlib import Path
import sys,json,math,itertools,hashlib
O=Path(__file__).resolve().parents[1]
import cadlib as B
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Shape
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.gp import gp_Pnt,gp_Dir,gp_Lin
M=json.loads((O/'model-index.json').read_text());Q=M['parts'];P={};sha=M['source_step_sha256']
assert hashlib.sha256((O/'MASCOT.step').read_bytes()).hexdigest()==sha
for n,q in Q.items():
 s=TopoDS_Shape();assert BRepTools.Read_s(s,str(O/'cache'/(n+'.brep')),BRep_Builder());P[n]=(s,q['bounds_mm'])
physical=[n for n in P if Q[n]['kind']!='RESERVE'];mods={'HEAD':0,'CHEST':150,'ABDOMEN':300}
def overlap(a,b):return all(min(a[i+3],b[i+3])-max(a[i],b[i])>1e-5 for i in range(3))
def hits(s,names,parts=P):
 bb=B.bounds(s);out=[]
 for n in names:
  t,b=parts[n]
  if not overlap(bb,b):continue
  v=B.common_volume(s,t)
  if v is None or v>1e-3:out.append(dict(part=n,volume_mm3=v))
 return out
def write(name,data):
 (O/'verification'/name).write_text(json.dumps(dict(source_step_sha256=sha,**data),indent=2));print(name,{k:v for k,v in data.items() if k in ['checks','failures','pass_']},flush=True)
if '--camera-only' not in sys.argv and '--sensing-only' not in sys.argv:
 if '--skip-static' not in sys.argv:
  static=[]
  for a,b in itertools.combinations(physical,2):
   if not overlap(P[a][1],P[b][1]):continue
   v=B.common_volume(P[a][0],P[b][0])
   if v is None or v>1e-3:static.append(dict(a=a,b=b,volume_mm3=v))
  write('static-interference.json',dict(checks=len(physical)*(len(physical)-1)//2,failures=len(static),pass_=not static,intersections=static))
 if '--static-only' in sys.argv:sys.exit()
 rows=[]
 for n in P:
  if Q[n]['kind']=='RESERVE':rows.append(dict(reserve=n,hits=hits(P[n][0],physical)))
 write('connector-keepouts.json',dict(checks=len(rows),failures=sum(bool(r['hits']) for r in rows),rows=rows,scope='Reserved volumes, not actual purchased plug/cable qualification'))
 for mode in ['hook','gate']:
  rows=[];count=0
  for m,x in mods.items():
   if mode=='hook' and m=='ABDOMEN' or mode=='gate' and m=='CHEST':continue
   roles=['hook','servo_wheel','horn_fastener'] if mode=='hook' else ['gate','gate_wheel','gate_horn_fastener']
   moving=[n for n in physical if Q[n]['module']==m and Q[n]['role'] in roles];fixed=[n for n in physical if n not in moving]
   pivot=(x+132,0,88) if mode=='hook' else (x+(36.5 if m=='HEAD' else 135),0,60)
   for a in range(0,76 if mode=='hook' else 91,1):
    angle=-a if mode=='hook' or m=='ABDOMEN' else a
    for n in moving:
     count+=1;sh=B.rot(P[n][0],pivot,(0,1,0),angle);hh=hits(sh,fixed)
     if hh:rows.append(dict(module=m,angle=angle,moving=n,hits=hh))
  write(mode+'-motion.json',dict(checks=count,failures=len(rows),pass_=not rows,rows=rows,note='1deg sampling; no continuous-sweep or torque/lock retention guarantee'))

 # Cargo: useful lengths measured between the CLOSED gate inner faces.
 rows=[];opening=[n for n in physical if Q[n]['role'] not in ['gate','gate_wheel','gate_horn_fastener']]
 for mode,active,shift,end in [('three',['HEAD','CHEST','ABDOMEN'],0,433.5),('two',['HEAD','ABDOMEN'],-150,283.5)]:
  pp={}
  for n in opening:
   if Q[n]['module'] not in active:continue
   s=P[n][0]
   if Q[n]['module']=='ABDOMEN':s=B.move(s,dx=shift)
   pp[n]=(s,B.bounds(s))
  for length in [110,220,330]:
   can_fit=length<=end-38
   yaw_limit=next((a/100 for a in range(0,3001) if length*math.sin(math.radians(a/100))+50*math.cos(math.radians(a/100))>80),30)
   for yaw in [0,3,5,10]:
    for cy in [-3,0,3]:
     c=(38+end)/2;sh=B.rot(B.box(c-length/2,c+length/2,cy-25,cy+25,0,50),(c,cy,0),(0,0,1),yaw)
     hh=hits(sh,list(pp),pp)
     bb=B.bounds(sh);longitudinal=bb[0]>=38 and bb[3]<=end
     rows.append(dict(configuration=mode,length=length,yaw_deg=yaw,y_offset=cy,nominal_length_fit=can_fit,within_closed_gate_faces=longitudinal,sidewall_yaw_limit_deg=yaw_limit,hits=hh))
 write('cargo-passage.json',dict(checks=len(rows),failures=sum(bool(r['hits']) or not r['within_closed_gate_faces'] for r in rows),rows=rows,includes_expected_failures=True,scope='Aligned and adverse single-object cases; unloaded3U cannot fit2modules. No dynamic capture guarantee.'))

 rows=[]
 for m,x in mods.items():
  # battery leaves vertically; this includes all other equipment
  name=m+'_VEGA650_BODY'
  for dz in [0,.5,2,5,15,30,60,100]:rows.append(dict(operation='battery_up',module=m,delta=dz,hits=hits(B.move(P[name][0],dz=dz),[n for n in physical if n!=name])))
  # board removal after its leads and own fasteners have been disconnected
  for role in ['pi4','motor_driver','lidar']:
   names=[n for n in physical if Q[n]['module']==m and (Q[n]['role']==role or role=='pi4' and Q[n]['role']=='pi4_connector')]
   excluded=names+[n for n in physical if Q[n]['module']==m and Q[n]['role'] in {'pi4':['pi_fastener'],'motor_driver':['driver_fastener'],'lidar':['lidar_mount_top','lidar_mount_bottom','lidar_standoff','lidar_plate','lidar_tape']}[role]]
   for dz in [0,2,5,15,30,60]:
     for name in names:rows.append(dict(operation=role+'_up',module=m,part=name,delta=dz,hits=hits(B.move(P[name][0],dz=dz),[n for n in physical if n not in excluded and Q[n]['module']==m])))
 write('service-paths.json',dict(checks=len(rows),failures=sum(bool(r['hits']) for r in rows),rows=rows,preconditions='UNDOCK before board service (a neighbouring locked hook obstructed driver removal in the docked trial). Battery strap/lead removed; selected board fasteners/leads disconnected. Other local hardware remains.'))

if '--mechanical-only' in sys.argv:sys.exit()
ray_cache={};ray_parts=None
def ray(o,t,names,parts=P):
 global ray_cache,ray_parts
 if parts is not ray_parts:ray_cache={};ray_parts=parts
 v=[t[i]-o[i] for i in range(3)];dist=math.sqrt(sum(a*a for a in v));u=[a/dist for a in v];rb=[min(o[i],t[i])-.01 for i in range(3)]+[max(o[i],t[i])+.01 for i in range(3)];out=[]
 for n in names:
  s,bb=parts[n]
  if not all(min(rb[i+3],bb[i+3])-max(rb[i],bb[i])>0 for i in range(3)):continue
  if n not in ray_cache:
   it=IntCurvesFace_ShapeIntersector();it.Load(s,1e-7);ray_cache[n]=it
  it=ray_cache[n];it.Perform(gp_Lin(gp_Pnt(*o),gp_Dir(*u)),.3,dist-.3)
  if it.NbPnt():out.append(n)
 return out
def fov(o,t):
 v=[t[i]-o[i] for i in range(3)];a=math.radians(M['camera_down_deg']);d=-v[0]*math.cos(a)-v[2]*math.sin(a);up=-v[0]*math.sin(a)+v[2]*math.cos(a);dist=math.sqrt(sum(x*x for x in v))
 return dict(distance_mm=dist,in_focus_range=dist>=80,in_fov=d>0 and abs(v[1])<=d*math.tan(math.radians(27)) and abs(up)<=d*math.tan(math.radians(22)))
if '--camera-only' not in sys.argv:
 rows=[]
 for config,active,shift in [('single_HEAD',['HEAD'],0),('single_CHEST',['CHEST'],0),('single_ABDOMEN',['ABDOMEN'],0),('two',['HEAD','ABDOMEN'],-150),('three',list(mods),0)]:
  pp={}
  for n in physical:
   if Q[n]['module'] not in active:continue
   s=P[n][0];s=B.move(s,dx=shift) if Q[n]['module']=='ABDOMEN' else s;pp[n]=(s,B.bounds(s))
  for m in active:
   x=mods[m]+(shift if m=='ABDOMEN' else 0);ld=M['lidar_datum'];tl=math.radians(M.get('lidar_tilt_deg',0));o=[x+ld[0],ld[1],ld[2]];obs=[n for n in pp if not(Q[n]['module']==m and Q[n]['role']=='lidar')];angles=[]
   for deg in range(360):   # the scan plane, tilted back lidar_tilt_deg with the C1 (R36I)
    a=math.radians(deg);hh=ray(o,[o[0]+1000*math.cos(a)*math.cos(tl),o[1]+1000*math.sin(a),o[2]-1000*math.cos(a)*math.sin(tl)],obs,pp)
    angles.append(dict(deg=deg,blocked_by=hh))
   rows.append(dict(configuration=config,module=m,clear_degrees=sum(not a['blocked_by'] for a in angles),angles=angles))
 write('lidar-rays.json',dict(rows=rows,scope='1degree rays in the C1 scan plane (lidar_datum, lidar_tilt_deg), closed hooks/gates. Connected neighbour C1 bodies INCLUDED. Unknown cables/housing not qualified. Masks do not restore missing returns.'))
# Final tag blindness is explicitly represented, not hidden behind lidar navigation.
rows=[]
for lead,follow,shift in [('HEAD','CHEST',0),('HEAD','ABDOMEN',-150),('CHEST','ABDOMEN',0)]:
 for gap in [0,10,20,40,60,80,100,150,250]:
  x=mods[lead];pp={}
  for n in physical:
   if Q[n]['module'] not in [lead,follow]:continue
   sh=P[n][0]
   if Q[n]['module']==follow:sh=B.move(sh,dx=shift+gap)
   if Q[n]['module']==lead and Q[n]['role'] in ['hook','servo_wheel','horn_fastener']:sh=B.rot(sh,(x+132,0,88),(0,1,0),-75)
   pp[n]=(sh,B.bounds(sh))
  o=[mods[follow]+shift+gap+8,34,80];obs=[n for n in pp if not(Q[n]['module']==follow and Q[n]['role'] in ['camera','camera_fastener'])];pts=[]
  for dy,dz in itertools.product([-5.625,0,5.625],repeat=2):
   t=[x+66.05,34+dy,74.5+dz];f=fov(o,t);hh=ray(o,t,obs,pp);pts.append(dict(target=t,blocked=hh,**f,visible=f['in_focus_range'] and f['in_fov'] and not hh))
  rows.append(dict(lead=lead,follow=follow,gap=gap,visible=sum(p['visible'] for p in pts),points=pts))
write('camera-docking.json',dict(rows=rows,qualified_continuous_docking=False,nominal_full_tag_visible_all_gaps=all(r['visible']==9 for r in rows),reason='Inset tag face66.05/34/74.5, common front camera8/34/80 pitch'+f"{M['camera_down_deg']:g}"+'. Geometry only; optical datum, pixels, exposure and detector performance unqualified.'))
pp=P.copy()
for n in physical:
 if Q[n]['module']=='HEAD' and Q[n]['role'] in ['gate','gate_wheel','gate_horn_fastener']:
  sh=B.rot(P[n][0],(36.5,0,60),(0,1,0),90);pp[n]=(sh,B.bounds(sh))
rows=[];obs=[n for n in physical if Q[n]['module']=='HEAD' and Q[n]['role'] not in ['camera','camera_fastener']]
for front in [-300,-200,-150,-100,-80,-50,-20,0,20]:
 pts=[]
 for xx,yy in itertools.product([front,front+55,front+110],[-20,0,20]):
  t=[xx,yy,50];f=fov([8,34,80],t);hh=ray([8,34,80],t,obs,pp);pts.append(dict(point=t,blocked=hh,**f,visible=f['in_focus_range'] and f['in_fov'] and not hh))
 rows.append(dict(block_min_x=front,visible_top_points=sum(p['visible'] for p in pts),points=pts))
write('camera-cargo.json',dict(rows=rows,scope='Nominal110mm horizontal block top; forward camera does not observe a completely enclosed load or rear ejection.'))
write('requirements.json',dict(printed_count=M['printed_count'],printed_per_module=M['printed_per_module'],servo_count=M['servo_count'],gate_count=M['gate_count'],overall_bounds_mm=[min(P[n][1][i] for n in physical) for i in range(3)]+[max(P[n][1][i+3] for n in physical) for i in range(3)],unit110_pitch_limit_distance_mm=(110-104.8)/math.tan(math.radians(1.5)),box_required_height_at_1m_mm=104.8+1000*math.tan(math.radians(1.5)),push_height_mm=60,quasi_static_mu_threshold=25/60,manufacturing_release=False))
