"""MASCOT mechanism scenarios in MuJoCo. Writes results/<scenario>.json and replay traces.

  static   each module settles on the floor: wheel vs skid load, penetration
  drive    straight-line speed and spin in place: single module and welded 3-module train
  tip      single HEAD drives into a standing box: tipped / pushed / stalled, swept over
           box tier, box mass, box-floor friction and approach duty
  tipload  working sequence: gate open, tip a standing box, drive over it, collect, close
  load     2- and 3-module trains: front gate open, drive over lying boxes, rear gate
           collects them, front gate closes, then carry 0.3 m and spin 90 deg; then eject through the
           rear gate, close it and look back at the boxes with the HEAD camera
  funnel   [cad|extNN] lying box off-centre and turned: does the head funnel guide it in
  dock     [cad|round|H] docking by contact (no weld), then carry / spin / tug / push
  vision_dock [deg]  follower docks using only its camera and the leader's AprilTag (needs opencv)
  camera_views  what the cameras see: tag envelope, lying boxes ahead, loaded boxes (needs opencv)

Ground-truth positions drive the scripted sequences. This checks the mechanism,
not perception. Friction values are swept because none has been measured.
Usage: run_scenarios.py [static|drive|tip|load|tipload|funnel|dock|vision_dock|camera_views|all] [--quick|--trace-only]
"""
from pathlib import Path
import json,math,sys,time,itertools
import numpy as np
import mujoco
sys.path.insert(0,str(Path(__file__).parent))
import mascot_sim as S

O=Path(__file__).resolve().parents[1];E=O/'results';E.mkdir(exist_ok=True);T=O/'model/traces';T.mkdir(parents=True,exist_ok=True)
QUICK='--quick' in sys.argv;TRACE_ONLY='--trace-only' in sys.argv
def save(name,data):
 fl={k:dict(samples=v[0],deepest_mm=v[1]) for k,v in sorted(S.FLOOR_LOG.items())};S.FLOOR_LOG.clear()
 (E/f'{name}.json').write_text(json.dumps(dict(source_step_sha256=S.BODIES['source_step_sha256'],physical_test=False,**data,
  robot_floor_contacts=fl),indent=1))
 if fl:print('FLOOR CONTACT',name,fl,flush=True)
 print('wrote',name,{k:v for k,v in data.items() if not isinstance(v,(list,dict))},flush=True)

class Trace:
 """Body poses at 30 Hz for the browser replay."""
 def __init__(s,m,bodies):s.m=m;s.ids=[m.body(b).id for b in bodies];s.names=bodies;s.frames=[]
 def __call__(s,dr):
  d=dr.d;s.frames.append([round(d.time,3)]+[[*np.round(d.xpos[i],5).tolist(),*np.round(d.xquat[i],5).tolist()] for i in s.ids])
 def write(s,name,meta):
  (T/f'{name}.json').write_text(json.dumps(dict(bodies=s.names,frames=s.frames,**meta),separators=(',',':')))

def forward(dr,mod,duty):dr.drive(mod,-duty,-duty)     # module front is -x
def spin(dr,mod,duty):dr.drive(mod,duty,-duty)
def geoms_of(m,body_prefix):
 return {g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.startswith(body_prefix)}

def static():
 rows=[]
 for mod in ('HEAD','CHEST','ABDOMEN'):
  m,d=S.build([(mod,0.0)]);dr=S.Driver(m,d)
  for part in ('gate','hook'):
   if m.nu and f'{mod}_{part}' in [m.actuator(i).name for i in range(m.nu)]:dr.servo(f'{mod}_{part}',0)
  dr.run(1.0)
  wheels=geoms_of(m,f'{mod}_wheel');floor=m.geom('floor').id
  skid={g for g in range(m.ngeom) if m.geom_bodyid[g]==m.body(mod).id and m.geom_type[g]==mujoco.mjtGeom.mjGEOM_SPHERE and m.geom_size[g][0]>0.01}
  fw=S.contact_forces(m,d,lambda a,b:(a in wheels and b==floor) or (b in wheels and a==floor))
  fs=S.contact_forces(m,d,lambda a,b:(a in skid and b==floor) or (b in skid and a==floor))
  tot=sum(m.body_mass[m.body_rootid==m.body(mod).id]) if False else float(sum(m.body_mass))
  pen=min([d.contact[i].dist for i in range(d.ncon)] or [0])
  p,yaw,pitch,roll=S.pose(m,d,mod)
  rows.append(dict(module=mod,mass_kg=round(tot,4),wheel_share=round(fw/(fw+fs),3),wheel_N=round(fw,3),skid_N=round(fs,3),
   pitch_deg=round(math.degrees(pitch),2),roll_deg=round(math.degrees(roll),2),min_contact_dist_mm=round(pen*1000,3),chassis_z_mm=round(p[2]*1000,2)))
 mb=json.loads((O.parent.parent/'hardware/cad/verification/mass-budget.json').read_text())['modules']
 save('static',dict(rows=rows,expected_wheel_share_from_mass_budget=[mb[r['module']]['wheel_share'] for r in rows]))

def drive():
 rows=[]
 m,d=S.build([('HEAD',0.0)]);dr=S.Driver(m,d);dr.servo('HEAD_gate',0);dr.servo('HEAD_hook',0);dr.run(0.3)
 forward(dr,'HEAD',1.0);dr.run(1.0);xa=S.pose(m,d,'HEAD')[0][0];dr.run(1.0);xb=S.pose(m,d,'HEAD')[0][0]
 rows.append(dict(case='single HEAD, duty 1.0 straight',speed_m_s=round((xa-xb)/1.0,3),model_no_load_m_s=round(S.MOTOR['no_load_rad_s']*0.03,3)))
 for label,mods in (('single HEAD',[('HEAD',0.0)]),('3-module train, welded',[('HEAD',0.0),('CHEST',S.PITCH),('ABDOMEN',2*S.PITCH)])):
  for mu_skid in (0.15,0.3):
   m,d=S.build(mods,params=dict(mu_skid=mu_skid));dr=S.Driver(m,d)
   for mod,_ in mods:
    for part in ('gate','hook'):
     if f'{mod}_{part}' in [m.actuator(i).name for i in range(m.nu)]:dr.servo(f'{mod}_{part}',0)
   dr.run(0.3);y0=S.pose(m,d,'HEAD')[1]
   for mod,_ in mods:spin(dr,mod,1.0)
   last=[y0];acc=[0.0]
   def cb(dr):
    y=S.pose(dr.m,dr.d,'HEAD')[1];dy=(y-last[0]+math.pi)%(2*math.pi)-math.pi;acc[0]+=dy;last[0]=y
   dr.run(3.0,cb,0.005)
   rows.append(dict(case=f'{label}, spin in place duty +-1, mu_skid {mu_skid}',yaw_deg_in_3s=round(math.degrees(acc[0]),1),
    yaw_rate_deg_s=round(math.degrees(acc[0])/3,1)))
 save('drive',dict(rows=rows))

def head_box_px(m,d):
 """Box pixels in the HEAD (front) camera at 640 x 480, from segmentation (an ideal detector):
 the front-camera load check. After driving over a box, 'loaded' = the box is no longer in view."""
 box=[g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.startswith('box')]
 with mujoco.Renderer(m,480,640) as r:
  r.enable_segmentation_rendering();r.update_scene(d,camera='HEAD_camera');seg=r.render()
 return int(((seg[...,1]==mujoco.mjtObj.mjOBJ_GEOM)&np.isin(seg[...,0],box)).sum())
def box_mask_seg(m,d,cam='HEAD_camera',W=640,H=480):
 """Box pixels from segmentation rendering (an ideal box detector), H x W bool."""
 box=[g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.startswith('box')]
 with mujoco.Renderer(m,H,W) as r:
  r.enable_segmentation_rendering();r.update_scene(d,camera=cam);seg=r.render()
 return (seg[...,1]==mujoco.mjtObj.mjOBJ_GEOM)&np.isin(seg[...,0],box)

def estimate_box_axis(m,d,cam='HEAD_camera',W=640,H=480):
 """Lying box axis from one camera image, the way the real robot can do it (no depth): in each image column
 the lowest box pixel is on a near bottom edge of the box, on the floor, so it projects to the floor exactly
 (camera height and tilt known). Those floor points form one or two straight edges. The edge seen over more
 columns sets the direction (an edge seen almost end-on is short in the image and unreliable). A long edge
 (> 75 mm) is a side: the axis is parallel to it, 25 mm (half the 50 mm box width) beyond it. A short edge
 is the end: the axis is square to it through its middle. The camera's top-edge view is not used: 80 mm
 above the floor it sees the far top edges almost edge-on.
 Returns (point on the axis at the box's near end, unit axis direction away from the camera, edge lengths
 m) in world xy, or None."""
 mk=box_mask_seg(m,d,cam,W,H);cid=m.camera(cam).id
 c=d.cam_xpos[cid].copy();R=d.cam_xmat[cid].reshape(3,3);f=(H/2)/math.tan(math.radians(m.cam_fovy[cid])/2)
 pts=[]
 for u in range(1,W-1):
  col=np.nonzero(mk[:,u])[0]
  if not len(col) or col[-1]>=H-1:continue
  ray=R@np.array([(u+0.5-W/2)/f,-(col[-1]+1.0-H/2)/f,-1.0])
  if ray[2]>=-1e-6:continue
  pts.append((c+(-c[2]/ray[2])*ray)[:2])
 if len(pts)<12:return None
 P=np.array(pts)
 # the silhouette's end columns show only part of a vertical edge: their lowest pixel is not on the floor and
 # projects far off. Drop points more than 15 mm from the median of their neighbours.
 keep=[i for i in range(len(P)) if np.linalg.norm(P[i]-np.median(P[max(0,i-3):i+4],axis=0))<0.015]
 P=P[keep]
 if len(P)<12:return None
 a,b=P[0],P[-1];ab=(b-a)/max(np.linalg.norm(b-a),1e-9)
 dist=np.abs((P[:,0]-a[0])*ab[1]-(P[:,1]-a[1])*ab[0]);k=int(np.argmax(dist))
 segs=[P[:k+1],P[k:]] if dist[k]>0.004 and 3<k<len(P)-4 else [P]
 fit=[]
 for sg in segs:
  for _ in range(2):                                   # refit without points over 3 mm off the line
   mu=sg.mean(0);_,_,vt=np.linalg.svd(sg-mu);e=vt[0];res=np.abs((sg-mu)@np.array([-e[1],e[0]]))
   if len(sg)>6 and (res>0.003).any():sg=sg[res<=0.003] if (res<=0.003).sum()>=4 else sg
  mu=sg.mean(0);_,_,vt=np.linalg.svd(sg-mu);e=vt[0];pr=(sg-mu)@e
  nrm=np.array([-e[1],e[0]]);nrm=nrm if np.dot(nrm,mu-c[:2])>0 else -nrm
  fit.append(dict(n=len(sg),e=e,nrm=nrm,L=float(pr.max()-pr.min()),lo=mu+e*pr.min(),hi=mu+e*pr.max()))
 ref=max(fit,key=lambda s:s['n'])
 if ref['L']>0.075:                                   # a side: axis parallel, 25 mm beyond
  u=ref['e'] if np.dot(ref['e'],ref['lo']-c[:2])<0 else -ref['e']    # pointing along the side, away from the near end
  ends=sorted((ref['lo'],ref['hi']),key=lambda q:np.dot(q,u));near=ends[0]+ref['nrm']*0.025
 else:                                                # the end: axis square to it through its middle
  u=ref['nrm'];near=(ref['lo']+ref['hi'])/2
 u=u if np.dot(u,near-c[:2])>=0 else -u
 return near,u/np.linalg.norm(u),[round(s['L'],3) for s in fit]

def axis_error(m,d,est,body='box0'):
 """Estimated axis vs the true box axis: (yaw error deg, distance of the true centre from the estimated axis mm)."""
 b=m.body(body).id;tc=d.xpos[b][:2];tu=d.xmat[b].reshape(3,3)[:2,0];tu=tu/np.linalg.norm(tu)
 pt,u=est[0],est[1];ang=math.degrees(math.atan2(u[0]*tu[1]-u[1]*tu[0],u[0]*tu[0]+u[1]*tu[1]));ang=((ang+90)%180)-90
 off=abs((tc[0]-pt[0])*u[1]-(tc[1]-pt[1])*u[0])
 return round(ang,2),round(off*1000,1)

def front_camera_load_check(m,d,dr,mods):
 """Front-camera load check, run on a copy of the state so the scenario itself continues unchanged:
 close the head gate, back the train up 0.2 m, look ahead. Loaded = no box pixels in the HEAD camera.
 Backing up brings a box that jammed in the funnel mouth (below the camera's view) back into view.
 Returns (box pixels, box really inside: all corners behind the head gate's inner face, x >= 28 mm)."""
 d2=mujoco.MjData(m);mujoco.mj_copyData(d2,m,d);dr2=S.Driver(m,d2);dr2.target=dict(dr.target)
 dr2.servo('HEAD_gate',0);dr2.run(1.2)
 hid=m.body('HEAD').id;x0=d2.xpos[hid].copy();t=0.0
 for mod,_ in mods:forward(dr2,mod,-0.4)
 while np.linalg.norm(d2.xpos[hid][:2]-x0[:2])<0.2 and t<3:dr2.run(0.05);t+=0.05
 for mod,_ in mods:dr2.drive(mod,0,0)
 dr2.run(0.3);b=m.body('box0').id;R=d2.xmat[hid].reshape(3,3);g=[i for i in range(m.ngeom) if m.geom_bodyid[i]==b][0]
 c=np.array([[sx,sy,sz] for sx in (-1,1) for sy in (-1,1) for sz in (-1,1)])*m.geom_size[g]
 w=d2.geom_xpos[g]+c@d2.geom_xmat[g].reshape(3,3).T;x=((w-d2.xpos[hid])@R)[:,0]
 return head_box_px(m,d2),bool(x.min()>=0.028)

def tilt_deg(d,b):
 up=d.xmat[b].reshape(3,3)[:,2];return math.degrees(math.acos(max(-1,min(1,abs(up[2])))))

def tip(trace_cases=()):
 """Single HEAD drives at a standing box. Head gate open (90 deg, the working sequence) and,
 for comparison, closed. Driving stops 0.3 s after the box passes 75 deg or after 2.5 s."""
 rows=[];tiers=(1,2,3);masses=(0.05,0.1,0.2,0.4);mus=(0.2,0.3,0.4,0.6);duties=(0.5,1.0);gates=(90,0)
 if QUICK:masses=(0.1,);mus=(0.3,0.5);duties=(0.5,)
 for gate,tier,mass,mu,duty in itertools.product(gates,tiers,masses,mus,duties):
  L,W,H=S.BOX_SIZES[tier];bx=-0.10-W/2          # box face 100 mm ahead: clear of the opening gate arc (58 mm)
  box=S.box_xml('box',tier,(bx,0,L/2),mass=mass,upright=True)
  m,d=S.build([('HEAD',0.0)],[box],params=dict(mu_box_floor=mu));dr=S.Driver(m,d);dr.servo('HEAD_gate',gate);dr.servo('HEAD_hook',0)
  tr=Trace(m,['HEAD','HEAD_gate','HEAD_hook','HEAD_wheel_L','HEAD_wheel_R','box']) if (gate,tier,mass,mu,duty) in trace_cases else None
  b=m.body('box').id;dr.run(1.2,tr,1/30) if tr else dr.run(1.2)
  x_start=d.xpos[b][0];forward(dr,'HEAD',duty);maxpitch=0.0;t=0.0;fell=None;first=None
  gid={g for g in range(m.ngeom) if m.geom_bodyid[g]==b}
  while t<2.5:
   dr.run(0.01,tr,1/30) if tr else dr.run(0.01);t+=0.01
   maxpitch=max(maxpitch,abs(S.pose(m,d,'HEAD')[2]))
   if first is None:
    for i in range(d.ncon):
     c=d.contact[i];g=c.geom2 if c.geom1 in gid else c.geom1 if c.geom2 in gid else None
     if g is not None and g!=m.geom('floor').id:first=dict(body=m.body(m.geom_bodyid[g]).name,z_mm=round(float(c.pos[2])*1000,1));break
   if fell is None and tilt_deg(d,b)>75:fell=t
   if fell is not None and t>fell+0.3:break
  dr.drive('HEAD',0,0);dr.run(0.6,tr,1/30) if tr else dr.run(0.6)
  tilt=tilt_deg(d,b);moved=abs(d.xpos[b][0]-x_start);bz=float(d.xpos[b][2]);rx=S.pose(m,d,'HEAD')[0][0]
  outcome=('TIPPED' if bz<0.035 else 'TIPPED_ONTO_ROBOT') if tilt>60 else ('PUSHED' if moved>0.05 else 'STALLED')
  rows.append(dict(gate_deg=gate,tier=tier,box_mass_kg=mass,mu_box_floor=mu,duty=duty,outcome=outcome,first_contact=first,
   box_tilt_deg=round(tilt,1),box_slid_mm=round(moved*1000,1),box_centre_z_mm=round(bz*1000,1),
   box_centre_ahead_of_robot_front_mm=round(float(rx-d.xpos[b][0])*1000,1),robot_max_pitch_deg=round(math.degrees(maxpitch),2)))
  print(rows[-1],flush=True)
  if tr:tr.write(f'tip_g{gate}_t{tier}_m{mass}_mu{mu}_d{duty}',dict(config='single',scenario='tip',gate_deg=gate,outcome=outcome,tier=tier,mu_box_floor=mu,box_mass_kg=mass,duty=duty,box_sizes={'box':S.BOX_SIZES[tier]},box_upright=True))
 save('tip',dict(rows=rows,criterion='TIPPED: box > 60 deg from vertical and lying on the floor (centre z < 35 mm); TIPPED_ONTO_ROBOT: fallen but resting on the robot; PUSHED: upright, slid > 50 mm; else STALLED'))

def tipload(trace_cases=()):
 """Working sequence: train with head gate open drives at a STANDING box, tips it, keeps driving
 over it so it enters the passage (funnel), rear gate collects it, head gate closes, carry + spin."""
 cases=[('two',[('HEAD',0.0),('ABDOMEN',S.PITCH)],(1,2)),('three',[('HEAD',0.0),('CHEST',S.PITCH),('ABDOMEN',2*S.PITCH)],(1,2,3))]
 rows=[]
 for (cfg,mods,tiers),mu,mass,yaw in itertools.product(cases,(0.4,0.6),(0.05,0.2),(0,20)):
  for tier in tiers:
   if TRACE_ONLY and (cfg,tier,mu,mass,yaw) not in trace_cases:continue
   L,W,H=S.BOX_SIZES[tier];box=S.box_xml('box0',tier,(-0.10-W/2,0.005,L/2),euler=(0,0,yaw),mass=mass,upright=True)
   m,d=S.build(mods,[box],params=dict(mu_box_floor=mu));dr=S.Driver(m,d);rear=mods[-1][0]
   for mod,_ in mods:
    if f'{mod}_hook' in [m.actuator(i).name for i in range(m.nu)]:dr.servo(f'{mod}_hook',0)
   dr.servo('HEAD_gate',90);dr.servo(f'{rear}_gate',0)
   tr=Trace(m,[b for b,_ in mods]+['HEAD_gate',f'{rear}_gate']+[f'{b}_hook' for b,_ in mods if b!='ABDOMEN']+[f'{b}_wheel_{s}' for b,_ in mods for s in 'LR']+['box0']) if (cfg,tier,mu,mass,yaw) in trace_cases else None
   run=lambda s:dr.run(s,tr,1/30) if tr else dr.run(s)
   run(1.2);b=m.body('box0').id;hid=m.body('HEAD').id
   def rel():
    R=d.xmat[hid].reshape(3,3);p=R.T@(d.xpos[b]-d.xpos[hid]);return p
   for mod,_ in mods:forward(dr,mod,0.5)
   t=0.0;fell=None;inside=False
   while t<10:
    run(0.02);t+=0.02
    if fell is None and tilt_deg(d,b)>75:fell=t
    p=rel()
    if fell is not None and d.xpos[b][2]<0.035 and p[0]-L/2>0.045:inside=True;break
   run(0.15)
   for mod,_ in mods:dr.drive(mod,0,0)
   dr.servo('HEAD_gate',0);run(1.2)
   closed=bool(abs(d.qpos[m.jnt_qposadr[m.joint('HEAD_gate').id]])<math.radians(8));px=head_box_px(m,d);px_back,in_back=front_camera_load_check(m,d,dr,mods)
   x0=d.xpos[hid][0]
   for mod,_ in mods:forward(dr,mod,0.6)
   while abs(d.xpos[hid][0]-x0)<0.3 and t<25:run(0.05);t+=0.05
   last=[S.pose(m,d,'HEAD')[1]];acc=[0.0]
   def cb(dr):
    if tr:tr(dr)
    y=S.pose(dr.m,dr.d,'HEAD')[1];dy=(y-last[0]+math.pi)%(2*math.pi)-math.pi;acc[0]+=dy;last[0]=y
   for mod,_ in mods:spin(dr,mod,1.0)
   ts=0
   while abs(acc[0])<math.pi/2 and ts<6:dr.run(0.02,cb,1/30);ts+=0.02
   for mod,_ in mods:dr.drive(mod,0,0)
   run(0.5);p=rel();gr=(283.5 if cfg=='two' else 433.5)/1000
   kept=bool(0.028<=p[0]-L/2 and p[0]+L/2<=gr+0.01 and abs(p[1])<0.04 and abs(p[2]-0.025)<0.02)
   rows.append(dict(config=cfg,tier=tier,mu_box_floor=mu,box_mass_kg=mass,box_yaw_deg=yaw,tipped=fell is not None,
    tip_time_s=None if fell is None else round(fell,2),entered_passage=inside,front_gate_closed=closed,head_camera_box_px=px,head_camera_box_px_after_backup=px_back,box_inside_after_backup=in_back,retained_after_carry_and_spin=kept,
    ok=bool(fell is not None and inside and closed and kept)))
   print(rows[-1],flush=True)
   if tr:tr.write(f'tipload_{cfg}_t{tier}_mu{mu}_m{mass}_y{yaw}',dict(scenario='tipload',config=cfg,boxes=[tier],tier=tier,mu_box_floor=mu,box_mass_kg=mass,box_yaw_deg=yaw,ok=rows[-1]['ok'],box_sizes={'box0':S.BOX_SIZES[tier]},box_upright=True))
 if TRACE_ONLY:return
 save('tipload',dict(rows=rows,sequence='head gate 90 deg open, rear gate closed, drive duty 0.5 at a standing box (optionally yawed 20 deg, 5 mm off centre), keep driving until it lies inside behind the head gate, close gate, carry 0.3 m, spin 90 deg'))

def funnel(tag='cad',trace_cases=()):
 """Entry funnel capture envelope: train with head gate open drives (duty 0.5) at a LYING box
 that is off-centre (dy) and turned (yaw). Captured = box ends lying inside the passage behind
 the head gate, within 10 deg of straight. Jam = train stops moving or box pushed ahead > 0.4 m."""
 rows=[];cases=[('two',[('HEAD',0.0),('ABDOMEN',S.PITCH)],(1,2)),('three',[('HEAD',0.0),('CHEST',S.PITCH),('ABDOMEN',2*S.PITCH)],(3,))]
 dys=(0,15,30,45);yaws=(0,20,40,60)
 for (cfg,mods,tiers) in cases:
  for tier,dy,yaw in itertools.product(tiers,dys,yaws):
   if TRACE_ONLY and (cfg,tier,dy,yaw) not in trace_cases:continue
   L=S.BOX_SIZES[tier][0];half=0.5*(L*abs(math.cos(math.radians(yaw)))+0.05*abs(math.sin(math.radians(yaw))))
   box=S.box_xml('box0',tier,(-0.06-half,dy/1000,0.025),euler=(0,0,yaw),mass=0.1)
   ext=0.0
   if tag.startswith('ext'):   # ext40 = +40 mm on the CAD 31 deg line; ext60s35 = +60 mm at slope 0.35 (19 deg)
    e,_,sl=tag[3:].partition('s');ext=(float(e)/1000,float(sl)/100) if sl else float(e)/1000
   m,d=S.build(mods,[box],params=dict(mu_box_floor=0.4,funnel_ext_m=ext));dr=S.Driver(m,d);rear=mods[-1][0]
   for mod,_ in mods:
    if f'{mod}_hook' in [m.actuator(i).name for i in range(m.nu)]:dr.servo(f'{mod}_hook',0)
   dr.servo('HEAD_gate',90);dr.servo(f'{rear}_gate',0)
   tr=Trace(m,[b for b,_ in mods]+['HEAD_gate',f'{rear}_gate']+[f'{b}_wheel_{s}' for b,_ in mods for s in 'LR']+['box0']) if (cfg,tier,dy,yaw) in trace_cases else None
   run=lambda s:dr.run(s,tr,1/30) if tr else dr.run(s)
   run(1.2);b=m.body('box0').id;hid=m.body('HEAD').id
   def rel():
    R=d.xmat[hid].reshape(3,3);p=R.T@(d.xpos[b]-d.xpos[hid]);bx=R.T@d.xmat[b].reshape(3,3)[:,0]
    return p,math.degrees(math.atan2(bx[1],bx[0]))
   for mod,_ in mods:forward(dr,mod,0.5)
   t=0.0;x_prev=d.xpos[hid][0];still=0.0;status='TIMEOUT'
   while t<8:
    run(0.05);t+=0.05;p,yw=rel()
    if p[0]-L/2>0.045 and d.xpos[b][2]<0.035:status='CAPTURED';break
    if abs(d.xpos[hid][0]-x_prev)<0.0015:still+=0.05
    else:still=0.0
    x_prev=d.xpos[hid][0]
    if still>0.6:status='JAMMED';break
    if -p[0]>0.40:status='PUSHED_AHEAD';break
   run(0.3);p,yw=rel();yw=((yw+90)%180)-90;px=head_box_px(m,d);px_back,in_back=front_camera_load_check(m,d,dr,mods)
   if status=='CAPTURED' and abs(yw)>10:status='CAPTURED_SKEWED'
   rows.append(dict(funnel=tag,config=cfg,tier=tier,dy_mm=dy,yaw_deg=yaw,status=status,final_yaw_deg=round(yw,1),final_y_mm=round(float(p[1])*1000,1),time_s=round(t,2),head_camera_box_px=px,head_camera_box_px_after_backup=px_back,box_inside_after_backup=in_back))
   print(rows[-1],flush=True)
   if tr:tr.write(f'funnel_{tag}_{cfg}_t{tier}_dy{dy}_y{yaw}',dict(scenario='funnel',funnel=tag,config=cfg,boxes=[tier],tier=tier,dy_mm=dy,yaw_deg=yaw,status=status,mu_box_floor=0.4,box_mass_kg=0.1,box_sizes={'box0':S.BOX_SIZES[tier]}))
 if TRACE_ONLY:return
 save(f'funnel-{tag}',dict(rows=rows,criterion='CAPTURED: lying inside behind the head gate within 10 deg; CAPTURED_SKEWED: inside but > 10 deg; JAMMED: train stopped 0.6 s; PUSHED_AHEAD: box shoved > 0.4 m ahead'))

class Hold:
 """Lead module holds its position with wheel encoders (PD), as the real robot does while docking."""
 def __init__(s,m,d,mod):
  s.d=d;s.j=[m.jnt_qposadr[m.joint(f'{mod}_wheel_{x}').id] for x in 'LR'];s.v=[m.jnt_dofadr[m.joint(f'{mod}_wheel_{x}').id] for x in 'LR']
  s.a=[m.actuator(f'{mod}_drive_{x}').id for x in 'LR'];s.q0=[d.qpos[j] for j in s.j];s.on=True
 def __call__(s,dr=None):
  if s.on:
   for a,j,v,q in zip(s.a,s.j,s.v,s.q0):s.d.ctrl[a]=float(np.clip(-40*(s.d.qpos[j]-q)-1.0*s.d.qvel[v],-1,1))

def dock(trace_cases=(),socket='cad'):
 """Mechanical docking with real contact (no weld): the follower starts 40 mm behind the docked
 position, off-centre by dy and turned by yaw, drives in at duty 0.4; the lead's hook (open -75 deg)
 then closes (up to two retries: open to -30 deg, nudge, close). Docked = within 1.5 mm / 1 mm / 1 deg of the docked pose with the hook closed.
 Retention: carry forward/back, spin 360 deg, tug of war (both full power apart) and push together.
 Guides: exact rod/socket primitives (radial gap 0.15 mm); hook/catch from fine decomposition."""
 rows=[]
 import os
 pairs=tuple(tuple(x.split(',')) for x in os.environ.get('DOCK_PAIRS','HEAD,CHEST;HEAD,ABDOMEN;CHEST,ABDOMEN').split(';'))
 for (lead,fol),dy,yaw in itertools.product(pairs,(0,4,8),(0,3,6)):
  if TRACE_ONLY and (lead,fol,dy,yaw) not in trace_cases:continue
  m,d=S.build([(lead,0.0),(fol,S.PITCH+0.040,dy/1000,math.radians(yaw))],params=dict(socket=socket),weld_docked=False);dr=S.Driver(m,d)
  for mod in (lead,fol):
   for part in ('gate','hook'):
    if f'{mod}_{part}' in [m.actuator(i).name for i in range(m.nu)]:dr.servo(f'{mod}_{part}',0)
  dr.servo(f'{lead}_hook',-75)
  tr=Trace(m,[lead,fol,f'{lead}_hook']+[f'{b}_wheel_{s}' for b in (lead,fol) for s in 'LR']+[f'{b}_gate' for b in (lead,fol) if b in S.GATE_RANGE]) if (lead,fol,dy,yaw) in trace_cases else None
  run=lambda s,cb=None:dr.run(s,cb or tr,1/30) if (tr or cb) else dr.run(s)
  run(0.8);li=m.body(lead).id;fi=m.body(fol).id;hj=m.jnt_qposadr[m.joint(f'{lead}_hook').id]
  def relp():
   R=d.xmat[li].reshape(3,3);p=R.T@(d.xpos[fi]-d.xpos[li]);Rf=R.T@d.xmat[fi].reshape(3,3)
   return p[0]-S.PITCH,p[1],math.degrees(math.atan2(Rf[1,0],Rf[0,0]))
  hold=Hold(m,d,lead)
  def rh(sec):
   n=int(round(sec/0.005))
   for _ in range(n):dr.step(10);hold();(tr(dr) if tr and int(d.time*1000)%33<5 else None)
  forward(dr,fol,0.4);t=0.0;prev=relp()[0];still=0.0
  while t<5:
   rh(0.02);t+=0.02;dx=relp()[0]
   still=still+0.02 if abs(dx-prev)<0.0002 else 0.0;prev=dx
   if dx<0.0005 or still>0.4:break
  dr.servo(f'{lead}_hook',0);rh(0.9);retries=0
  while math.degrees(d.qpos[hj])<-5 and retries<2:   # hook stopped on the catch: open to -30, nudge the follower, close again
   retries+=1;dr.servo(f'{lead}_hook',-30);rh(0.4);forward(dr,fol,0.2);rh(0.3);dr.servo(f'{lead}_hook',0);rh(0.9)
  forward(dr,fol,0.0);rh(0.3);hold.on=False;dr.drive(lead,0,0)
  dx,dyy,dyw=relp();hook=math.degrees(d.qpos[hj])
  docked=bool(abs(dx)<0.0015 and abs(dyy)<0.001 and abs(dyw)<1.0 and hook>-5)
  worst=dict(dx=0.0,dy=0.0,yaw=0.0,hook=0.0,hook_torque=0.0,catch_r=0.0,catch_ang=0.0,fold=0.0)
  def catch_state():   # catch sleeve centre (follower-local 7,-28,88 mm) in the lead's hook frame (pivot 132,0,88)
   R=d.xmat[li].reshape(3,3);Rf=d.xmat[fi].reshape(3,3);c=R.T@(d.xpos[fi]+Rf@np.array([0.007,-0.028,0.088])-d.xpos[li])
   dx,dz=c[0]-0.132,c[2]-0.088;r=math.hypot(dx,dz);ang=math.degrees(math.atan2(dz,dx))-math.degrees(d.qpos[hj])
   return r,ang    # docked: r = 25.0 mm, ang = 0; the claw holds while r stays near 25 and |ang| is within its ~20 deg span
  def watch(dr):
   if tr:tr(dr)
   a,b,c=relp();worst['dx']=max(worst['dx'],abs(a));worst['dy']=max(worst['dy'],abs(b));worst['yaw']=max(worst['yaw'],abs(c))
   r,ang=catch_state();worst['catch_r']=max(worst['catch_r'],r);worst['catch_ang']=max(worst['catch_ang'],abs(ang));worst['fold']=max(worst['fold'],abs(math.degrees(S.pose(m,d,lead)[2]-S.pose(m,d,fol)[2])))
   worst['hook']=min(worst['hook'],math.degrees(d.qpos[hj]));worst['hook_torque']=max(worst['hook_torque'],abs(float(d.actuator_force[m.actuator(f'{lead}_hook').id])))
  phases=[]
  if docked:
   for name,cmd,sec in (('carry_forward',lambda:[forward(dr,x,0.8) for x in (lead,fol)],1.0),('carry_back',lambda:[forward(dr,x,-0.8) for x in (lead,fol)],1.0),
                        ('spin_360',lambda:[spin(dr,x,1.0) for x in (lead,fol)],None),
                        ('tug_of_war',lambda:(forward(dr,lead,1.0),forward(dr,fol,-1.0)),1.0),('push_together',lambda:(forward(dr,lead,-1.0),forward(dr,fol,1.0)),1.0)):
    for k in worst:worst[k]=0.0
    cmd()
    if sec:run(sec,watch)
    else:
     last=[S.pose(m,d,lead)[1]];acc=[0.0];ts=0
     def cbs(dr):
      watch(dr);y=S.pose(dr.m,dr.d,lead)[1];dyv=(y-last[0]+math.pi)%(2*math.pi)-math.pi;acc[0]+=dyv;last[0]=y
     while abs(acc[0])<2*math.pi and ts<10:run(0.02,cbs);ts+=0.02
    for x in (lead,fol):dr.drive(x,0,0)
    run(0.3,watch)
    phases.append(dict(phase=name,max_catch_radius_mm=round(worst['catch_r']*1000,2),max_catch_angle_deg=round(worst['catch_ang'],1),max_fold_deg=round(worst['fold'],2),max_floor_gap_mm=round(worst['dx']*1000,2),
     max_offset_mm=round(worst['dy']*1000,2),max_twist_deg=round(worst['yaw'],2),
     min_hook_deg=round(worst['hook'],1),max_hook_servo_Nm=round(worst['hook_torque'],3),held=bool(worst['catch_r']<0.0259 and worst['catch_ang']<15 and worst['hook']>-10)))
  rows.append(dict(socket=socket,lead=lead,follower=fol,start_dy_mm=dy,start_yaw_deg=yaw,docked=docked,final_gap_mm=round(dx*1000,2),final_offset_mm=round(dyy*1000,2),
   final_twist_deg=round(dyw,2),hook_deg=round(hook,1),hook_retries=retries,retention=phases,held_all=bool(docked and all(p['held'] for p in phases))))
  print({k:v for k,v in rows[-1].items() if k!='retention'},[ (p['phase'],p['max_catch_radius_mm'],p['max_catch_angle_deg'],p['max_fold_deg'],p['held']) for p in phases],flush=True)
  if tr:tr.write(f'dock_{socket}_{lead}_{fol}_dy{dy}_y{yaw}',dict(scenario='dock',socket=socket,config=f'{lead}+{fol}',boxes=[],box_sizes={},dy_mm=dy,yaw_deg=yaw,docked=docked,held_all=rows[-1]['held_all'],mu_box_floor=0,box_mass_kg=0))
 if TRACE_ONLY:return
 save(f'dock-{socket}'+os.environ.get('DOCK_TAG',''),dict(rows=rows,criterion='docked: |gap|<1.5 mm, |offset|<1 mm, |twist|<1 deg, hook > -5 deg; held: catch sleeve centre stays within 25.9 mm of the hook pivot (docked 25.0; claw inner radius 28.1 minus sleeve 2.5, +0.3) and within 15 deg of the claw centre line, hook > -10 deg. fold = relative pitch of the two modules; floor gap = gap at the module origins (floor level)'))

def vision_dock(down=None,trace_cases=()):
 """Docking guided only by the follower's camera. Every 0.1 s the follower renders its camera at
 1280 x 960 (the B0176 is 5 MP), finds the leader's AprilTag (OpenCV) and solves its pose (solvePnP),
 which gives the follower's offset and heading relative to the leader's axis. A pure-pursuit
 controller onto that axis drives mascot_base's wheel-speed loop (the ROS controller) until the tag
 is 4 mm from its docked position (or the tag is lost within 30 mm, inside the guides' 8 mm / 6 deg
 capture); then the same push + hook close as dock(). If the tag is lost further out, the follower
 backs up slowly, at most 60 mm, to find it again.
 Starts: 100-250 mm behind, up to 10 mm off-centre and 8 deg turned (where the tag is visible)."""
 import cv2,os
 sys.path.insert(0,str(O.parent/'ros2/src/mascot_base'))
 from mascot_base.control import WheelSpeedController,wheel_speeds,clamp_twist
 down=S.CAMERA['down_deg'] if down is None else down;S.CAMERA['down_deg']=down
 prm=cv2.aruco.DetectorParameters();prm.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
 det=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11),prm)
 h=0.0045;OBJ=np.array([[-h,h,0],[h,h,0],[h,-h,0],[-h,-h,0]])          # 9 mm black square
 W,Hh=1280,960;cd=math.radians(down)
 Rbc=np.array([[math.cos(cd),0,math.sin(cd)],[0,1,0],[-math.sin(cd),0,math.cos(cd)]])@np.array([[0,0,1],[-1,0,0],[0,-1,0]])  # optical -> base_link
 CAM=np.array([0.075-S.CAMERA['pos'][0],-S.CAMERA['pos'][1],S.CAMERA['pos'][2]])
 TAG=np.array([0.075-S.TAG['centre'][0],-S.TAG['centre'][1]])            # tag in the leader's base_link
 pairs=tuple(tuple(x.split(',')) for x in os.environ.get('VDOCK_PAIRS','HEAD,CHEST;CHEST,ABDOMEN').split(';'))
 rows=[]
 for (lead,fol),gap,dy,yaw in itertools.product(pairs,(0.10,0.25),(-10,0,10),(-8,0,8)):
  m,d=S.build([(lead,0.0),(fol,S.PITCH+gap,dy/1000,math.radians(yaw))],weld_docked=False);dr=S.Driver(m,d)
  for mod in (lead,fol):
   for part in ('gate','hook'):
    if f'{mod}_{part}' in [m.actuator(i).name for i in range(m.nu)]:dr.servo(f'{mod}_{part}',0)
  dr.servo(f'{lead}_hook',-75);dr.run(0.8)
  hold=Hold(m,d,lead);li=m.body(lead).id;fi=m.body(fol).id;hj=m.jnt_qposadr[m.joint(f'{lead}_hook').id]
  fy=(Hh/2)/math.tan(math.radians(m.cam_fovy[m.camera(f'{fol}_camera').id])/2);K=np.array([[fy,0,W/2],[0,fy,Hh/2],[0,0,1]])
  jl,jr=m.jnt_dofadr[m.joint(f'{fol}_wheel_R').id],m.jnt_dofadr[m.joint(f'{fol}_wheel_L').id]   # robot left = CAD R
  ctrl=(WheelSpeedController(),WheelSpeedController());want=S.TAGS[lead]
  def truth():   # follower base_link in the leader's base_link: x, y, heading
   R=d.xmat[li].reshape(3,3);Rf=R.T@d.xmat[fi].reshape(3,3);df=R.T@(d.xpos[fi]-d.xpos[li])+Rf@np.array([0.075,0,0])-np.array([0.075,0,0])
   return np.array([-df[0],-df[1],math.atan2(Rf[1,0],Rf[0,0])])
  ren=mujoco.Renderer(m,Hh,W);est=None;cmd=(0.0,0.0);t=0.0;frames=seen=0;errs=[];reached=False;lost=0.0;backed=0.0
  while t<20.0:
   if round(t*50)%5==0:
    ren.update_scene(d,camera=f'{fol}_camera');c,ids,_=det.detectMarkers(cv2.cvtColor(ren.render(),cv2.COLOR_RGB2GRAY));frames+=1
    raw=None
    if ids is not None and want in ids.ravel():
     k=list(ids.ravel()).index(want);ok,rv,tv=cv2.solvePnP(OBJ,c[k][0].astype(np.float64),K,None,flags=cv2.SOLVEPNP_IPPE_SQUARE)
     if ok:
      Rt,_=cv2.Rodrigues(rv);p=(CAM+Rbc@tv.ravel())[:2];n=Rbc@Rt@np.array([0,0,1.0])
      psi=math.atan2(-n[1],-n[0]);Rz=np.array([[math.cos(psi),-math.sin(psi)],[math.sin(psi),math.cos(psi)]])
      q=Rz.T@(-(p-Rz@TAG));raw=np.array([q[0],q[1],-psi])                # follower in the leader's base_link
      if abs(raw[2])<math.radians(20):
       est=raw if est is None else est+0.4*(raw-est);seen+=1;errs.append(raw-truth())
      else:raw=None
    if raw is None:
     lost+=0.1
     if est is not None and -S.PITCH-est[0]<0.03 and abs(est[1])<0.008 and abs(est[2])<math.radians(6):
      reached=True;break                  # lost at close range but inside the guides' capture (8 mm, 6 deg): push
     cmd=(0.0,0.0) if lost<0.3 or backed>0.06 else (-0.02,0.0)   # back up at most 60 mm to find the tag again
     backed+=0.002 if cmd[0]<0 else 0.0
    else:
     lost=0.0;gp=-S.PITCH-est[0];L=max(0.08,gp)
     if gp<0.004:reached=True;break
     v=min(0.04,max(0.015,0.5*gp));al=math.atan2(-est[1],L)-est[2]
     cmd=clamp_twist(v,2*v*math.sin(al)/L)
   tl,tr=wheel_speeds(*cmd);dl=ctrl[0].update(tl,-d.qvel[jl],0.02);drr=ctrl[1].update(tr,-d.qvel[jr],0.02)
   dr.drive(fol,-drr,-dl)
   for _ in range(4):dr.step(10);hold()
   t+=0.02
  ren.close()
  def rh(sec):
   for _ in range(int(round(sec/0.005))):dr.step(10);hold()
  def relp():
   R=d.xmat[li].reshape(3,3);p=R.T@(d.xpos[fi]-d.xpos[li]);Rf=R.T@d.xmat[fi].reshape(3,3)
   return p[0]-S.PITCH,p[1],math.degrees(math.atan2(Rf[1,0],Rf[0,0]))
  pre=relp();docked=False;hook=None;retries=0
  if reached:
   forward(dr,fol,0.4);prev=relp()[0];still=tt=0.0
   while tt<3:
    rh(0.02);tt+=0.02;dx=relp()[0];still=still+0.02 if abs(dx-prev)<0.0002 else 0.0;prev=dx
    if dx<0.0005 or still>0.4:break
   dr.servo(f'{lead}_hook',0);rh(0.9)
   while math.degrees(d.qpos[hj])<-5 and retries<2:
    retries+=1;dr.servo(f'{lead}_hook',-30);rh(0.4);forward(dr,fol,0.2);rh(0.3);dr.servo(f'{lead}_hook',0);rh(0.9)
   forward(dr,fol,0.0);rh(0.3);dx,dyy,dyw=relp();hook=math.degrees(d.qpos[hj])
   docked=bool(abs(dx)<0.0015 and abs(dyy)<0.001 and abs(dyw)<1.0 and hook>-5)
  e=np.abs(np.array(errs)) if errs else None
  rows.append(dict(lead=lead,follower=fol,camera_down_deg=down,image=[W,Hh],start_gap_mm=round(gap*1000),start_dy_mm=dy,start_yaw_deg=yaw,
   frames=frames,frames_with_tag=seen,reached_by_vision=reached,approach_s=round(t,2),
   at_push_gap_mm=round(float(pre[0])*1000,1),at_push_offset_mm=round(float(pre[1])*1000,1),at_push_twist_deg=round(float(pre[2]),2),
   pose_error_p90=None if e is None else dict(x_mm=round(float(np.percentile(e[:,0],90))*1000,1),y_mm=round(float(np.percentile(e[:,1],90))*1000,1),heading_deg=round(math.degrees(float(np.percentile(e[:,2],90))),1)),
   docked=docked,hook_deg=None if hook is None else round(hook,1),hook_retries=retries))
  print(rows[-1],flush=True)
 if TRACE_ONLY:return
 save(f'vision-dock-{down:g}'+os.environ.get('VDOCK_TAG',''),dict(rows=rows,camera_down_deg=down,criterion='docked as in dock-cad.json; reached_by_vision: the camera-only approach brought the follower to within 4 mm of the docked position (estimated)'))

def camera_views(trace_cases=()):
 """What the cameras can see, per camera tilt (15 / 17 / 20 deg), 640 x 480, robots settled on their skids.
 tag: is the leader's AprilTag detected by the follower 100-300 mm behind, off-centre by dy and
      turned by yaw (both signs)?
 lying_box: is a lying 1- or 3-tier box ahead of the HEAD visible, and fully inside the image?
 loaded_box: do any of the three cameras see a 1-tier box loaded in each module's passage?"""
 import cv2
 det=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11))
 W,Hh=640,480;out=dict(tag=[],lying_box=[],loaded_box=[])
 def settle(m,d,sec=0.5):
  for _ in range(int(sec/m.opt.timestep)):mujoco.mj_step(m,d)
 def render(m,d,cam):
  with mujoco.Renderer(m,Hh,W) as r:
   r.update_scene(d,camera=cam);return r.render()
 base=S.CAMERA['down_deg']
 for down in (15.0,17.0,20.0):
  S.CAMERA['down_deg']=down
  for gap,dy,yaw in itertools.product((0.10,0.20,0.25,0.30),(0,10,20),(0,5,10)):
   for sy,sw in ((1,1),(1,-1),(-1,1),(-1,-1)):
    if (dy==0 and sy<0) or (yaw==0 and sw<0):continue
    m,d=S.build([('HEAD',0.0),('CHEST',S.PITCH+gap,sy*dy/1000,math.radians(sw*yaw))],weld_docked=False);settle(m,d)
    _,ids,_=det.detectMarkers(cv2.cvtColor(render(m,d,'CHEST_camera'),cv2.COLOR_RGB2GRAY))
    out['tag'].append(dict(camera_down_deg=down,gap_mm=round(gap*1000),dy_mm=sy*dy,yaw_deg=sw*yaw,detected=bool(ids is not None and 10 in ids.ravel())))
  for ahead,lat,yw,tier in itertools.product((0.10,0.15,0.25,0.4,0.6,0.8),(0.0,0.08),(0,45),(1,3)):
   m,d=S.build([('HEAD',0.0)],[S.box_xml('box0',tier,(-0.035-ahead,lat,0.025),euler=(0,0,yw),mass=0.1)],weld_docked=False);settle(m,d,0.3)
   mk=box_mask_seg(m,d,'HEAD_camera',W,Hh);n=int(mk.sum());edge=bool(mk[0].any() or mk[-1].any() or mk[:,0].any() or mk[:,-1].any())
   out['lying_box'].append(dict(camera_down_deg=down,ahead_of_funnel_tip_m=ahead,lateral_m=lat,yaw_deg=yw,tier=tier,pixels=n,visible=n>200,whole_in_image=n>200 and not edge))
  mods=[('HEAD',0.0),('CHEST',S.PITCH),('ABDOMEN',2*S.PITCH)]
  m,d=S.build(mods,[S.box_xml(f'box{i}',1,(x,0.0,0.025),mass=0.1) for i,x in enumerate((0.10,0.25,0.40))]);settle(m,d)
  for cam in ('HEAD_camera','CHEST_camera','ABDOMEN_camera'):
   out['loaded_box'].append(dict(camera_down_deg=down,camera=cam,box_pixels=int(box_mask_seg(m,d,cam,W,Hh).sum())))
  print(down,'tag',sum(r['detected'] for r in out['tag'] if r['camera_down_deg']==down),'/',sum(r['camera_down_deg']==down for r in out['tag']),
        'lying visible',sum(r['visible'] for r in out['lying_box'] if r['camera_down_deg']==down),'loaded px',[r['box_pixels'] for r in out['loaded_box'] if r['camera_down_deg']==down],flush=True)
 S.CAMERA['down_deg']=base
 if TRACE_ONLY:return
 save('camera-views',dict(**out,method='MuJoCo render, OpenCV AprilTag36h11 detection; box pixels from segmentation (an ideal detector)'))

def load(trace_cases=()):
 cases=[('two',[('HEAD',0.0),('ABDOMEN',S.PITCH)],[[1],[1,1],[2]]),
        ('three',[('HEAD',0.0),('CHEST',S.PITCH),('ABDOMEN',2*S.PITCH)],[[1,1,1],[1,2],[2,1],[3]])]
 mus=(0.3,0.5) if not QUICK else (0.4,);masses=(0.05,0.2) if not QUICK else (0.1,)
 rows=[]
 for (cfg,mods,sets),mu,mass in itertools.product(cases,mus,masses):
  for boxes in sets:
   if TRACE_ONLY and (cfg,tuple(boxes),mu,mass) not in trace_cases:continue
   xs=[];x=-0.08;blist=[]
   for i,t in enumerate(boxes):
    L=S.BOX_SIZES[t][0];x-=L/2;blist.append(S.box_xml(f'box{i}',t,(x,0,0.025),mass=mass));xs.append(x);x-=L/2+0.04
   m,d=S.build(mods,blist,params=dict(mu_box_floor=mu));dr=S.Driver(m,d)
   rear=mods[-1][0]
   for mod,_ in mods:
    if f'{mod}_hook' in [m.actuator(i).name for i in range(m.nu)]:dr.servo(f'{mod}_hook',0)
   dr.servo('HEAD_gate',90);dr.servo(f'{rear}_gate',0);dr.run(1.2)
   tag=f'load_{cfg}_{"+".join(map(str,boxes))}_mu{mu}_m{mass}'
   tr=Trace(m,[b for b,_ in mods]+[f'{b}_gate' for b in ('HEAD',rear)]+[f'{b}_hook' for b,_ in mods if b!='ABDOMEN']+[f'{b}_wheel_{s}' for b,_ in mods for s in 'LR']+[f'box{i}' for i in range(len(boxes))]) if (cfg,tuple(boxes),mu,mass) in trace_cases else None
   ids=[m.body(f'box{i}').id for i in range(len(boxes))];hid=m.body('HEAD').id
   def rel(i):  # box min-x in HEAD frame
    R=d.xmat[hid].reshape(3,3);p=R.T@(d.xpos[ids[i]]-d.xpos[hid]);L=S.BOX_SIZES[boxes[i]][0];return p[0]-L/2,p
   for mod,_ in mods:forward(dr,mod,0.45)
   t=0;ok=False
   while t<8.0:
    dr.run(0.05,tr,1/30) if tr else dr.run(0.05);t+=0.05
    if all(rel(i)[0]>0.045 for i in range(len(boxes))):ok=True;break
   for mod,_ in mods:forward(dr,mod,0.45)
   dr.run(0.15,tr,1/30) if tr else dr.run(0.15)
   for mod,_ in mods:dr.drive(mod,0,0)
   dr.servo('HEAD_gate',0);dr.run(1.2,tr,1/30) if tr else dr.run(1.2)
   gate_closed=bool(abs(d.qpos[m.jnt_qposadr[m.joint('HEAD_gate').id]])<math.radians(8))
   # carry 0.3 m then spin ~90 deg
   x0=d.xpos[hid][0]
   for mod,_ in mods:forward(dr,mod,0.6)
   while abs(d.xpos[hid][0]-x0)<0.3 and t<20:dr.run(0.05,tr,1/30) if tr else dr.run(0.05);t+=0.05
   last=[S.pose(m,d,'HEAD')[1]];acc=[0.0]
   def cb(dr):
    if tr:tr(dr)
    y=S.pose(dr.m,dr.d,'HEAD')[1];dy=(y-last[0]+math.pi)%(2*math.pi)-math.pi;acc[0]+=dy;last[0]=y
   for mod,_ in mods:spin(dr,mod,1.0)
   ts=0
   while abs(acc[0])<math.pi/2 and ts<6:dr.run(0.02,cb,1/30);ts+=0.02
   for mod,_ in mods:dr.drive(mod,0,0)
   dr.run(0.5,tr,1/30) if tr else dr.run(0.5)
   end=[rel(i) for i in range(len(boxes))]
   gl=0.038;gr=(283.5 if cfg=='two' else 433.5)/1000
   kept=bool(all(gl-0.01<=e[0] and e[0]+S.BOX_SIZES[boxes[i]][0]<=gr+0.01 and abs(e[1][1])<0.04 and abs(e[1][2]-0.025)<0.02 for i,e in enumerate(end)))
   # eject: open the rear gate, drive forward until every box is behind the train, then on until the boxes are
   # clear of the closing flap (it sweeps 53 mm behind its axis, 15 mm inside the rear end), close the gate
   rear_end=(0.300 if cfg=='two' else 0.450)
   dr.servo(f'{rear}_gate',-90);dr.run(1.2,tr,1/30) if tr else dr.run(1.2)
   for mod,_ in mods:forward(dr,mod,0.45)
   te=0;out=False;t_out=None
   while te<8.0:
    dr.run(0.05,tr,1/30) if tr else dr.run(0.05);te+=0.05
    if t_out is None and all(rel(i)[0]>rear_end+0.01 for i in range(len(boxes))):out=True;t_out=te
    if all(rel(i)[0]>rear_end+0.05 for i in range(len(boxes))):break
   for mod,_ in mods:dr.drive(mod,0,0)
   dr.servo(f'{rear}_gate',0);dr.run(1.2,tr,1/30) if tr else dr.run(1.2)
   rear_closed=bool(abs(d.qpos[m.jnt_qposadr[m.joint(f'{rear}_gate').id]])<math.radians(8))
   # check with the front camera: drive on 0.35 m, turn round, look back at the ejected boxes
   x1=d.xpos[hid].copy()
   for mod,_ in mods:forward(dr,mod,0.6)
   while np.linalg.norm(d.xpos[hid][:2]-x1[:2])<0.35 and te<20:dr.run(0.05,tr,1/30) if tr else dr.run(0.05);te+=0.05
   last=[S.pose(m,d,'HEAD')[1]];acc2=[0.0]
   def cb2(dr):
    if tr:tr(dr)
    y=S.pose(dr.m,dr.d,'HEAD')[1];dy=(y-last[0]+math.pi)%(2*math.pi)-math.pi;acc2[0]+=dy;last[0]=y
   for mod,_ in mods:spin(dr,mod,1.0)
   ts2=0
   while abs(acc2[0])<math.pi and ts2<10:dr.run(0.02,cb2,1/30);ts2+=0.02
   for mod,_ in mods:dr.drive(mod,0,0)
   dr.run(0.5,tr,1/30) if tr else dr.run(0.5)
   px=head_box_px(m,d)
   upright=bool(all(abs(d.xpos[ids[i]][2]-0.025)<0.01 for i in range(len(boxes))))
   rows.append(dict(config=cfg,boxes=boxes,mu_box_floor=mu,box_mass_kg=mass,collected=ok,front_gate_closed=gate_closed,
    retained_after_carry_and_spin=kept,spin_deg=round(math.degrees(acc[0]),1),spin_time_s=round(ts,2),
    box_minx_head_frame_mm=[round(float(e[0])*1000,1) for e in end],
    ejected=out,eject_time_s=None if t_out is None else round(t_out,2),rear_gate_closed_after=rear_closed,boxes_lying_flat_after=upright,
    head_camera_box_px_after_turn=px))
   print(rows[-1],flush=True)
   if tr:tr.write(tag,dict(scenario='load',config=cfg,boxes=boxes,mu_box_floor=mu,box_mass_kg=mass,box_sizes={f'box{i}':S.BOX_SIZES[b] for i,b in enumerate(boxes)}))
 if TRACE_ONLY:return
 save('load',dict(rows=rows,gate_inner_faces_head_frame_mm=dict(front=38,rear_two=283.5,rear_three=433.5),
  sequence='collect over the boxes, close the head gate, carry 0.3 m, spin 90 deg; then eject: open the rear gate '
  '(-90), drive forward until every box is behind the train (eject time) and on until it is 50 mm clear of the rear end, '
  'close the gate, drive on 0.35 m, turn 180 deg and count box '
  'pixels in the HEAD camera (640 x 480, ideal segmentation)'))

def box_pose():
 """How well the HEAD camera alone (640 x 480) finds a lying box's long axis: tiers 1..3, 0.2..0.7 m ahead of
 the robot front, 0/+-60 mm off the robot's line, turned 0..90 deg, gate open (as when approaching)."""
 rows=[]
 for tier,ahead,dy,yaw in itertools.product((1,2,3),(0.2,0.35,0.5,0.7),(0,60,-60),(0,20,40,60,90)):
  m,d=S.build([('HEAD',0.0)],[S.box_xml('box0',tier,(-0.035-ahead,dy/1000,0.025),euler=(0,0,yaw),mass=0.1)])
  dr=S.Driver(m,d);dr.servo('HEAD_gate',90);dr.servo('HEAD_hook',0);dr.run(1.0)
  est=estimate_box_axis(m,d)
  e=axis_error(m,d,est) if est else (None,None)
  rows.append(dict(tier=tier,box_centre_ahead_of_front_m=ahead,dy_mm=dy,yaw_deg=yaw,found=est is not None,yaw_error_deg=e[0],axis_offset_error_mm=e[1],
   edges_mm=[round(x*1000) for x in est[2]] if est else None))
 ok=[r for r in rows if r['found']]
 q=lambda k,p:round(float(np.percentile([abs(r[k]) for r in ok],p)),1)
 print('box_pose found',len(ok),'/',len(rows),'yaw p50/p90',q('yaw_error_deg',50),q('yaw_error_deg',90),'offset p50/p90',q('axis_offset_error_mm',50),q('axis_offset_error_mm',90),flush=True)
 save('box-pose',dict(rows=rows,method='segmentation mask (ideal detector) -> lowest box pixel per image column projected to the floor '
  '-> one or two bottom edges -> the edge seen over more columns sets the axis (side: parallel, 25 mm beyond; end: square '
  'through its middle). Error: yaw of the axis, and distance of the true box centre from the estimated axis'))

def align_load(trace_cases=()):
 """Camera-only alignment, then loading: the train looks at a lying box that is off its line and turned,
 finds the box axis (estimate_box_axis), turns to a point on that axis, drives there, turns onto the axis,
 looks again and corrects, then drives over the box with the head gate open. The robot knows its own
 pose from odometry (here the simulator's pose). A new estimate more than 15 deg or 40 mm off the last one is
 a bad view (the box does not move on its own) and is not used. Criterion as in funnel()."""
 rows=[];cases=[('two',[('HEAD',0.0),('ABDOMEN',S.PITCH)],(1,2),0.150),('three',[('HEAD',0.0),('CHEST',S.PITCH),('ABDOMEN',2*S.PITCH)],(3,),0.225)]
 for (cfg,mods,tiers,cx),tier,dy,yaw in [(c,t,dy,yw) for c in cases for t in c[2] for dy in (0,60) for yw in (20,40,60,90)]:
  L=S.BOX_SIZES[tier][0]
  m,d=S.build(mods,[S.box_xml('box0',tier,(-0.035-0.55,dy/1000,0.025),euler=(0,0,yaw),mass=0.1)],params=dict(mu_box_floor=0.4))
  dr=S.Driver(m,d);rear=mods[-1][0]
  for mod,_ in mods:
   if f'{mod}_hook' in [m.actuator(i).name for i in range(m.nu)]:dr.servo(f'{mod}_hook',0)
  dr.servo('HEAD_gate',90);dr.servo(f'{rear}_gate',0);dr.run(1.2)
  hid=m.body('HEAD').id;b=m.body('box0').id
  def centre():R=d.xmat[hid].reshape(3,3);return (d.xpos[hid]+R@np.array([cx,0,0]))[:2]
  def heading():R=d.xmat[hid].reshape(3,3);f=R@np.array([-1.0,0,0]);return math.atan2(f[1],f[0])
  def stop():
   for mod,_ in mods:dr.drive(mod,0,0)
   dr.run(0.25)
  sgn=[0]
  def turn_to(psi,tol=1.0):
   # a docked train scrubs its wheels sideways when it turns in place: below duty ~0.5 it does not turn at all
   if not sgn[0]:
    h0=heading()
    for mod,_ in mods:spin(dr,mod,0.8)
    dr.run(0.3);sgn[0]=1 if ((heading()-h0+math.pi)%(2*math.pi)-math.pi)>0 else -1;stop()
   for _ in range(3):
    for _ in range(1500):
     err=((psi-heading()+math.pi)%(2*math.pi)-math.pi)
     if abs(math.degrees(err))<tol:break
     duty=sgn[0]*math.copysign(0.9 if abs(math.degrees(err))>15 else 0.6,err)
     for mod,_ in mods:spin(dr,mod,duty)
     dr.run(0.01)
    stop()
    if abs(math.degrees(((psi-heading()+math.pi)%(2*math.pi)-math.pi)))<2*tol:break
  def drive_to(T):
   c0=centre();v=T-c0;D=float(np.linalg.norm(v))
   if D<0.005:return
   turn_to(math.atan2(v[1],v[0]))
   for mod,_ in mods:forward(dr,mod,0.45)
   for _ in range(600):
    if np.dot(centre()-c0,v/D)>=D-0.004:break
    dr.run(0.01)
   stop()
  def back_up(dist):
   c0=centre()
   for mod,_ in mods:forward(dr,mod,-0.45)
   for _ in range(600):
    if np.linalg.norm(centre()-c0)>=dist:break
    dr.run(0.01)
   stop()
  errs=[];t0=d.time;prev=None;rejected=0
  for it in range(5):
   est=estimate_box_axis(m,d)
   if est is None:break
   if prev is not None:                          # the box does not move on its own: a jump is a bad view, keep the last
    da=math.degrees(math.acos(min(1.0,abs(float(np.dot(est[1],prev[1]))))))
    dl=abs((est[0][0]-prev[0][0])*prev[1][1]-(est[0][1]-prev[0][1])*prev[1][0])
    if da>15 or dl>0.04:est=prev;rejected+=1
   prev=est
   errs.append(axis_error(m,d,est))
   pt,u=est[0],est[1];c=centre()
   lat=abs((c[0]-pt[0])*u[1]-(c[1]-pt[1])*u[0]);hd=abs(((math.atan2(u[1],u[0])-heading()+math.pi)%(2*math.pi)-math.pi))
   if it>0 and lat<0.012 and math.degrees(hd)<3:break
   if it>0 and lat>=0.012:back_up(0.25)          # room to come back onto the axis
   T=pt-u*(0.40+cx+0.035)                        # 400 mm short of the box on its axis, where the camera sees it best
   drive_to(T);turn_to(math.atan2(u[1],u[0]))
  R=d.xmat[hid].reshape(3,3);bu=R.T@d.xmat[b].reshape(3,3)[:,0];pre_yaw=((math.degrees(math.atan2(bu[1],bu[0]))+90)%180)-90
  pl=R.T@(d.xpos[b]-d.xpos[hid]);pre_dy=float(pl[1])
  for mod,_ in mods:forward(dr,mod,0.5)
  t=0.0;x_prev=centre().copy();still=0.0;status='TIMEOUT'
  while t<10:
   dr.run(0.05);t+=0.05;R=d.xmat[hid].reshape(3,3);p=R.T@(d.xpos[b]-d.xpos[hid])
   if p[0]-L/2>0.045 and abs(p[1])<0.04 and d.xpos[b][2]<0.035:status='CAPTURED';break
   if np.linalg.norm(centre()-x_prev)<0.0015:still+=0.05
   else:still=0.0
   x_prev=centre().copy()
   if still>0.6:status='JAMMED';break
  stop()
  rows.append(dict(config=cfg,tier=tier,start_dy_mm=dy,start_yaw_deg=yaw,estimates=len(errs),estimates_rejected=rejected,estimate_errors_yaw_deg_offset_mm=errs,
   before_entry_box_yaw_deg=round(pre_yaw,1),before_entry_box_offset_mm=round(pre_dy*1000,1),status=status,time_s=round(d.time-t0,1)))
  print(rows[-1],flush=True)
 save('align-load',dict(rows=rows,criterion='CAPTURED: box lying inside behind the head gate'))

def strip_xml(xs,h_mm,half=0.010):
 """Floor strip across the path, 20 mm wide, h_mm high, top edges rounded r 1 mm (h/2 if lower) by capsules
 along y. A square edge is parallel to the wheel axle: the cylinder-box contact then flips its normal from the
 side face to the top face and meets a sudden 3 mm 'penetration' (18 kN, the robot is thrown 80 mm up). Real
 thresholds and tile lips are rounded too."""
 h=h_mm/1000;r=min(0.001,h/2);a='contype="1" conaffinity="1" priority="1" condim="4" friction="0.5 0.002 0.0001" rgba=".4 .4 .4 1"'
 return (f'<geom name="floor_step" type="box" size="{half:.6g} 0.3 {(h-r)/2:.6g}" pos="{xs:.6g} 0 {(h-r)/2:.6g}" {a}/>'
  f'<geom name="floor_step_top" type="box" size="{half-r:.6g} 0.3 {r/2:.6g}" pos="{xs:.6g} 0 {h-r/2:.6g}" {a}/>'
  +''.join(f'<geom name="floor_step_e{i}" type="capsule" size="{r:.6g}" fromto="{xs+k*(half-r):.6g} -0.3 {h-r:.6g} {xs+k*(half-r):.6g} 0.3 {h-r:.6g}" {a}/>' for i,k in enumerate((-1,1))))

def floor_step():
 """Drive over a floor step (a strip across the path, rounded top edges) forwards, then back over it: a single
 robot and the docked 3-robot train, strip heights 1..5 mm, each at six positions along the path (whether a
 wheel or a skid meets the edge first decides single runs, so one position proves little). A run passes when
 the robot gets 0.25 m past the strip and back with every dock still closed (gap under 3 mm). Any robot part
 other than wheels and skids touching the floor or the strip is logged."""
 rows=[]
 for label,mods in (('single HEAD',[('HEAD',0.0)]),('3-robot train',[('HEAD',0.0),('CHEST',S.PITCH),('ABDOMEN',2*S.PITCH)])):
  for h in (0,1,2,3,5):
   for off in ((0,) if h==0 else (-8,-5,-2,1,4,7)):
    xs=-0.12+off/1000;S.FLOOR_LOG.clear()
    strip=strip_xml(xs,h) if h else ''
    m,d=S.build(mods,extra=strip,weld_docked=False);dr=S.Driver(m,d)   # docked by rod, slot and hook, as built
    for mod,_ in mods:
     for part in ('gate','hook'):
      if f'{mod}_{part}' in [m.actuator(i).name for i in range(m.nu)]:dr.servo(f'{mod}_{part}',0)
    dr.run(0.4);x0=S.pose(m,d,'HEAD')[0][0];rear=0.15*len(mods);S.FLOOR_LOG.clear()
    for mod,_ in mods:forward(dr,mod,0.5)
    t=0
    while S.pose(m,d,'HEAD')[0][0]>xs-rear-0.25 and t<8:dr.run(0.05);t+=0.05
    over=S.pose(m,d,'HEAD')[0][0]<=xs-rear-0.25;xf=S.pose(m,d,'HEAD')[0][0]
    for mod,_ in mods:forward(dr,mod,-0.5)
    t2=0
    while S.pose(m,d,'HEAD')[0][0]<x0 and t2<8:dr.run(0.05);t2+=0.05
    back=bool(over and S.pose(m,d,'HEAD')[0][0]>=x0)          # only counts once it had crossed
    gaps=[round(float(np.linalg.norm(d.xpos[m.body(b).id]-d.xpos[m.body(a).id])-S.PITCH)*1000,1) for (a,_),(b,_) in zip(mods,mods[1:])]
    for mod,_ in mods:dr.drive(mod,0,0)
    fl={k:dict(samples=v[0],deepest_mm=v[1]) for k,v in S.FLOOR_LOG.items()};S.FLOOR_LOG.clear()
    held=all(g<3 for g in gaps)
    rows.append(dict(robots=label,step_mm=h,strip_offset_mm=off,forward_over=bool(over),stopped_at_head_x_mm=None if over else round(xf*1000,1),
     forward_time_s=round(t,2),back_over=back,back_time_s=round(t2,2),docked_gap_change_mm=gaps,docks_held=held,passed=bool(back and held),
     robot_parts_on_floor_or_step=fl))
    print(rows[-1],flush=True)
 summary={f'{r} {h} mm':f"{sum(x['passed'] for x in rows if x['robots']==r and x['step_mm']==h)}/{sum(1 for x in rows if x['robots']==r and x['step_mm']==h)}"
          for r in ('single HEAD','3-robot train') for h in (0,1,2,3,5)}
 print(summary)
 save('floor-step',dict(rows=rows,passed=summary,note='duty 0.5 both ways; floor and strip friction 0.4 / 0.5; strip 20 mm wide with top edges rounded r 1 mm, centred 0.12 m ahead of the HEAD datum (x 0) plus strip_offset_mm'))

if __name__=='__main__':
 which=sys.argv[1] if len(sys.argv)>1 else 'all';t0=time.time()
 if which in('static','all'):static()
 if which in('drive','all'):drive()
 if which in('tip','all'):tip(trace_cases={(90,1,0.1,0.6,0.5),(90,1,0.1,0.3,0.5),(90,3,0.1,0.6,0.5),(90,3,0.1,0.3,1.0),(0,1,0.1,0.6,0.5)})
 if which=='funnel':funnel(sys.argv[2] if len(sys.argv)>2 and not sys.argv[2].startswith('-') else 'cad',trace_cases={('two',1,30,40),('two',1,45,20),('three',3,30,20),('two',2,15,40)})
 if which in('dock','all'):dock(trace_cases={('HEAD','CHEST',0,0),('HEAD','CHEST',8,6),('HEAD','ABDOMEN',4,3)},socket=sys.argv[2] if len(sys.argv)>2 and not sys.argv[2].startswith('-') else 'cad')
 if which in('tipload','all'):tipload(trace_cases={('three',1,0.6,0.05,0),('three',3,0.6,0.2,0),('two',2,0.6,0.05,20),('three',2,0.4,0.2,20)})
 if which=='camera_views':camera_views()
 if which=='vision_dock':vision_dock(float(sys.argv[2]) if len(sys.argv)>2 and not sys.argv[2].startswith('-') else None)
 if which in('floor_step','all'):floor_step()
 if which=='box_pose':box_pose()
 if which=='align_load':align_load()
 if which in('load','all'):load(trace_cases={('three',(1,1,1),0.3,0.05),('three',(3,),0.5,0.2),('two',(2,),0.3,0.05),('three',(1,2),0.5,0.05)})
 print('total',round(time.time()-t0),'s')
