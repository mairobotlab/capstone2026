"""MASCOT MuJoCo scene builder and small helpers shared by the scenario scripts.

Units: metres, kilograms, seconds, radians. Module-local frame as in the CAD: x from the
module front (entry side) to the rear/docking side, y to the left, z up, floor z=0.

Physical inputs and where they come from (see docs/Sim-Inputs-KO.md):
  mass, CoM, inertia        CAD BREP (revision in bodies.json) + cad/verification/mass-budget.json (model/assets/bodies.json)
  drive motor               Waveshare N20 12V 200 rpm, stall >= 1.2 kgf.cm, at 11.1 V
  servos (gate, hook)       M5Stack A076-B: 1.6 kgf.cm @4.8 V, 0.1 s/60 deg (run at 5 V)
  skid rockers              four, x 40 / 110 on both sides; R15 mm arc in x, tip z0.5 mm (R36G); each an R15 sphere
Friction values are NOT measured; scenarios sweep them.
"""
from pathlib import Path
import json,math
import numpy as np
import mujoco

O=Path(__file__).resolve().parents[1];A=O/'model/assets'
BODIES=json.loads((A/'bodies.json').read_text())
PITCH=0.150                      # docked module pitch (CAD: 150 mm)
KGFCM=0.0980665                  # N.m per kgf.cm
MOTOR=dict(stall_Nm=1.2*KGFCM*11.1/12,no_load_rad_s=200*2*math.pi/60*11.1/12,armature=2.2e-4)
SERVO=dict(torque_Nm=1.65*KGFCM,speed_rad_s=math.radians(60)/0.1,kp=3.0,damping=0.01)
SKIDS={m:[(x,y) for x in (0.040,0.110) for y in (0.0695,-0.0695)] for m in ('HEAD','CHEST','ABDOMEN')}   # R36G rockers, tip line centre
GATE_RANGE={'HEAD':(0,90),'ABDOMEN':(-90,0)}
BOX_SIZES={1:(0.110,0.050,0.050),2:(0.215,0.050,0.050),3:(0.320,0.050,0.050)}  # length, width, height (lying)
# One solid colour per box: tier 1 red, tier 2 yellow, tier 3 blue; the unload tower green, 50 x 50 x 150 mm (decided
# 2026-09-27; hues 49 deg or more apart). The real paint's values replace these once measured; a world's appearance.palette
# overrides them.
PALETTE=dict(tier1=(0.80,0.08,0.08,1),tier2=(0.95,0.80,0.08,1),tier3=(0.08,0.25,0.80,1),tower=(0.10,0.55,0.20,1))
TOWER_SIZE=(0.05,0.05,0.15)      # the unload landmark (m)
AXLE_X=0.075                     # drive axle in the module frame (base_link origin); mascot_base.robot.AXLE_X_CAD
# Sensors, module-local metres (CAD model-index.json: camera_datum, lidar_datum, docking_tag_face, *_IMU_GY521;
# print/markers/marker-manifest.json). Visual/sensing only: none of them changes the dynamics.
CAMERA=dict(pos=(0.008,0.034,0.080),down_deg=17,hfov_deg=54,aspect=4/3)   # Arducam B0176 (OV5647), looks forward (-x)
LIDAR=dict(pos=(0.086426,0.0,0.104797),tilt_deg=0.818)                   # RPLIDAR C1 scan centre, tilted back on its wedge plate (R36I)
IMU={'HEAD':(0.1306,0.0522,0.070),'CHEST':(0.1306,0.0522,0.070),'ABDOMEN':(0.0466,0.0242,0.070)}   # GY-521 board centre (CAD *_IMU_GY521)
TAGS={'HEAD':10,'CHEST':20,'HEAD2':11,'CHEST2':21,'HEAD3':12,'CHEST3':22}   # AprilTag36h11 on the rear inset face (a second set: 11, 21; v3 MJ: a third 12, 22)
TAG=dict(centre=(0.06605,0.034,0.0745),paper_m=0.01125)
DEFAULT=dict(mu_wheel=0.7,mu_skid=0.15,mu_box_floor=0.4,mu_robot_box=0.35,timestep=0.0005,funnel_ext_m=0.0,socket='cad',floor_half_m=3.0)

def _f(v):return ' '.join('%.6g'%x for x in v)

FUNNEL=dict(inner_x0=0.0,inner_y0=0.058,slope=0.604,thick=0.003,zlo=0.006,zhi=0.050)  # R36B head funnel inner line (0,58)->(30,40) mm

def funnel_ext_xml(ext_m,slope=None):
 """Trial extension of the head entry funnel: continues the CAD inner line forward by ext_m."""
 if ext_m<=0:return ''
 F=FUNNEL;sl=F['slope'] if slope is None else slope;s=[];L=math.hypot(ext_m,ext_m*sl)+0.002
 for sy in (1,-1):
  d=np.array([-1.0,sy*sl]);d/=np.linalg.norm(d);n=np.array([-d[1],d[0]])*(1 if sy>0 else -1)
  if n[1]*sy<0:n=-n
  a=np.array([F['inner_x0']+0.001,sy*F['inner_y0']]);mid=a+d*(L/2-0.001)+n*F['thick']/2
  ang=math.degrees(math.atan2(d[1],d[0]))
  s.append(f'<geom class="col" type="box" size="{L/2:.6g} {F["thick"]/2:.6g} {(F["zhi"]-F["zlo"])/2:.6g}" pos="{mid[0]:.6g} {mid[1]:.6g} {(F["zhi"]+F["zlo"])/2:.6g}" euler="0 0 {ang:.6g}" rgba=".9 .5 .2 1" group="1"/>')
 return ''.join(s)

def round_socket(sy):
 """R31..R36B round bore: r4.15 x4..24, entry cone r6.5->4.15 over x0..4 (24 tangent boxes)."""
 P=[];yc=sy*58.0;zc=43.0;P.append(dict(type='box',pos=[12,yc,24.95],size=[12,7,11.05]))
 for i in range(24):
  th=2*math.pi*i/24;ur=np.array([0,math.cos(th),math.sin(th)]);ut=np.array([0,-math.sin(th),math.cos(th)])
  P.append(dict(type='box',pos=(np.array([14,yc,zc])+ur*5.55).tolist(),size=[10,1.0,1.4],xyaxes=[1,0,0,*ut.tolist()]))
  p0=np.array([0,yc,zc])+ur*6.5;p1=np.array([4,yc,zc])+ur*4.15;g=(p1-p0)/np.linalg.norm(p1-p0);n=np.cross(g,ut);n=n if np.dot(n,ur)>0 else -n
  P.append(dict(type='box',pos=((p0+p1)/2+n*1.2).tolist(),size=[float(np.linalg.norm(p1-p0)/2),1.3,1.2],xyaxes=[*g.tolist(),*ut.tolist()]))
 return P

def slot_socket(sy,height_mm):
 """Vertical slot socket, module-local mm: width 8.3 (same lateral fit as the round bore), height H,
 x4..24, entry flare 13 mm wide over x0..4 on the sides and +2.35 mm on top/bottom."""
 H=float(height_mm);yc=sy*58.0;zc=43.0;hw=4.15;hh=H/2;t=1.4;P=[dict(type='box',pos=[12,yc,(13.9+zc-hh)/2-0.001],size=[12,7,(zc-hh-13.9)/2])]
 for s in (1,-1):
  P.append(dict(type='box',pos=[14,yc+s*(hw+t),zc],size=[10,t,hh+2*t]))              # side walls
  P.append(dict(type='box',pos=[14,yc,zc+s*(hh+t)],size=[10,hw+2*t,t]))              # top / bottom
  g=np.array([4,-s*2.35,0]);g/=np.linalg.norm(g);n=np.array([-g[1],g[0],0]);n=n if n[1]*s>0 else -n
  P.append(dict(type='box',pos=(np.array([2,yc+s*(hw+1.175),zc])+n*t).tolist(),size=[2.33,hh+2*t,t],xyaxes=[*g.tolist(),0,0,1]))   # side flare (local y = vertical, local z = wall normal)
  g=np.array([4,0,-s*2.35]);g/=np.linalg.norm(g);n=np.array([-g[2],0,g[0]]);n=n if n[2]*s>0 else -n
  P.append(dict(type='box',pos=(np.array([2,yc,zc+s*(hh+1.175)])+n*t).tolist(),size=[2.33,hw+2*t,t],xyaxes=[*g.tolist(),0,1,0]))     # top/bottom flare
 return P

def module_type(mod):
 """The CAD module of an instance name: HEAD2 (a second set's head) -> HEAD."""
 return mod.rstrip('0123456789')

def module_xml(mod,x,yaw=0.0,free=True,funnel_ext=0.0,y=0.0,socket='cad'):
 """One module. x,yaw place the module-local origin in the world. mod: its instance name (HEAD, HEAD2, ...)."""
 t=module_type(mod);b=BODIES['bodies'];c=b[f'{t}_chassis'];o=np.array(c['origin_m'])
 s=[f'<body name="{mod}" pos="{x:.6g} {y:.6g} 0" euler="0 0 {math.degrees(yaw):.6g}">']
 if free:s.append(f'<freejoint name="{mod}_free"/>')
 s.append(f'<inertial pos="{_f(c["com_m"])}" mass="{c["mass_kg"]:.6g}" fullinertia="{_f(c["fullinertia"])}"/>')
 s.append(f'<geom class="vis" mesh="{t}_chassis_visual" rgba=".62 .70 .78 1"/>')
 for p in c['collision']:s.append(f'<geom class="col" mesh="{p["file"][:-4]}"/>')
 prims=c.get('primitives_mm',[])
 if socket!='cad':   # comparison: replace the stored socket primitives (x < 30 mm) by the old round bore or a slot of given height
  gen=round_socket if socket=='round' else (lambda sy:slot_socket(sy,socket))
  prims=[p for p in prims if p['pos'][0]>30]+[p for sy in (1,-1) if t!='HEAD' for p in gen(sy)]
 for p in prims:   # exact docking rod / socket (see export_sim_assets.dock_primitives)
  pos=_f(np.array(p['pos'])/1000);sz=_f(np.array(p['size'])/1000)
  if p['type']=='cylinder':s.append(f'<geom class="col" type="cylinder" pos="{pos}" size="{sz}" euler="0 90 0"/>')
  elif 'xyaxes' in p:s.append(f'<geom class="col" type="box" pos="{pos}" size="{sz}" xyaxes="{_f(p["xyaxes"])}"/>')
  else:s.append(f'<geom class="col" type="box" pos="{pos}" size="{sz}"/>')
 for sx,sy in SKIDS[t]:s.append(f'<geom class="skid" pos="{sx} {sy} 0.0155"/>')   # R15 sphere: its section at the skid centre is the rocker arc
 if t=='HEAD':s.append(funnel_ext_xml(*funnel_ext) if isinstance(funnel_ext,tuple) else funnel_ext_xml(funnel_ext))
 cd=math.radians(CAMERA['down_deg']);fovy=math.degrees(2*math.atan(math.tan(math.radians(CAMERA['hfov_deg'])/2)/CAMERA['aspect']))
 s.append(f'<camera name="{mod}_camera" pos="{_f(CAMERA["pos"])}" xyaxes="0 1 0 {-math.sin(cd):.6g} 0 {math.cos(cd):.6g}" fovy="{fovy:.6g}"/>')
 s.append(f'<site name="{mod}_lidar" pos="{_f(LIDAR["pos"])}" euler="0 {LIDAR["tilt_deg"]} 0" size="0.004" group="4"/><site name="{mod}_imu" pos="{_f(IMU[t])}" size="0.004" group="4"/>')
 if mod in TAGS:   # printed tag on the rear inset face (normal +x), 0.05 mm proud of the face
  c=TAG['centre'];h=TAG['paper_m']/2
  s.append(f'<geom class="vis" type="box" size="{h:.6g} {h:.6g} 0.00005" pos="{c[0]+0.00005:.6g} {c[1]:.6g} {c[2]:.6g}" xyaxes="0 1 0 0 0 1" material="tag{TAGS[mod]}"/>')
 w=BODIES['wheels'][t]
 for side in ('L','R'):
  wb=b[f'{t}_wheel_{side}'];p=np.array(wb['origin_m'])-o
  s.append(f'<body name="{mod}_wheel_{side}" pos="{_f(p)}"><joint name="{mod}_wheel_{side}" type="hinge" axis="0 1 0" armature="{MOTOR["armature"]}" damping="1e-5"/>')
  s.append(f'<inertial pos="0 0 0" mass="{wb["mass_kg"]:.6g}" diaginertia="{_f([wb["fullinertia"][0],wb["fullinertia"][1],wb["fullinertia"][2]])}"/>')
  s.append(f'<geom class="wheel" size="{w["radius_m"]:.6g} {w["half_width_m"]:.6g}" euler="90 0 0"/><geom class="vis" mesh="{t}_wheel_{side}_visual" rgba=".15 .15 .15 1"/></body>')
 for part,rng in (('gate',GATE_RANGE.get(t)),('hook',(-75,0) if f'{t}_hook' in b else None)):
  if not rng:continue
  gb=b[f'{t}_{part}'];p=np.array(gb['origin_m'])-o
  s.append(f'<body name="{mod}_{part}" pos="{_f(p)}"><joint name="{mod}_{part}" type="hinge" axis="0 1 0" range="{rng[0]} {rng[1]}" limited="true" damping="{SERVO["damping"]}" armature="1e-5"/>')
  s.append(f'<inertial pos="{_f(gb["com_m"])}" mass="{gb["mass_kg"]:.6g}" fullinertia="{_f(gb["fullinertia"])}"/>')
  s.append(f'<geom class="vis" mesh="{t}_{part}_visual" rgba="{".85 .55 .2 1" if part=="gate" else ".3 .6 .35 1"}"/>')
  for q in gb['collision']:s.append(f'<geom class="col" mesh="{q["file"][:-4]}"/>')
  s.append('</body>')
 s.append('</body>');return '\n'.join(s)

def box_xml(name,tier,pos,euler=(0,0,0),mass=0.05,upright=False,rgba=None):
 L,W,H=BOX_SIZES[tier]
 if upright:size=(W/2,H/2,L/2)
 else:size=(L/2,W/2,H/2)
 return (f'<body name="{name}" pos="{_f(pos)}" euler="{_f(euler)}"><freejoint name="{name}_free"/>'
         f'<geom name="{name}" class="box" type="box" size="{_f(size)}" mass="{mass:.6g}" rgba="{_f(rgba or PALETTE[f"tier{tier}"])}"/></body>')

ROBOT_ORDER=('head','chest','abdomen','head2','chest2','abdomen2','head3','chest3','abdomen3')   # (a second set: the same modules, suffix 2; v3 MJ: a third, 3)

def world_scene(w):
 """A world (the dict of a world YAML, see worldgen.py) -> (modules, box XML, params, extra XML, spawn) for build().
 Robot poses are base_link (middle of the drive axle, on the floor); heading_deg is the direction it drives forward.
 spawn: robot -> (x, y, heading rad)."""
 app=w.get('appearance') or {};pal={**PALETTE,**(app.get('palette') or {})}
 robots=w.get('robots') or {'head':{}};mods=[];spawn={}
 for r in [r for r in ROBOT_ORDER if r in robots]:
  c=robots[r];h=math.radians(c.get('heading_deg',0.0));yaw=h-math.pi      # the module frame faces -x
  mods.append((r.upper(),c.get('x',0.0)-math.cos(yaw)*AXLE_X,c.get('y',0.0)-math.sin(yaw)*AXLE_X,yaw));spawn[r]=(c.get('x',0.0),c.get('y',0.0),h)
 boxes=[box_xml(f'box{i}',b['tier'],(b['x'],b['y'],BOX_SIZES[b['tier']][0]/2 if b.get('upright') else 0.025),euler=(0,0,b.get('heading_deg',0.0)),
                mass=b.get('mass',0.1),upright=b.get('upright',False),rgba=pal[f"tier{b['tier']}"]) for i,b in enumerate(w.get('boxes',[]))]
 params=dict(w.get('physics') or {});extra='';a=w.get('arena')
 if a:
  sx,sy=a['size'] if 'size' in a else (2*a.get('half_size',2.0),)*2;hg,t=a.get('wall_height',0.3),0.02
  params.setdefault('floor_half_m',max(sx,sy)/2+0.5)
  for i,(px,py,hx,hy) in enumerate(((sx/2+t,0,t,sy/2+2*t),(-sx/2-t,0,t,sy/2+2*t),(0,sy/2+t,sx/2,t),(0,-sy/2-t,sx/2,t))):
   extra+=f'<geom name="wall{i}" type="box" pos="{px:.6g} {py:.6g} {hg/2:.6g}" size="{hx:.6g} {hy:.6g} {hg/2:.6g}" contype="3" conaffinity="3" rgba="{_f(app.get("wall_rgba",(.6,.6,.65,1)))}"/>'
 T=w.get('tower')
 if T:
  sz=T.get('size',TOWER_SIZE)
  extra+=f'<geom name="tower" type="box" pos="{T["x"]:.6g} {T["y"]:.6g} {sz[2]/2:.6g}" size="{sz[0]/2:.6g} {sz[1]/2:.6g} {sz[2]/2:.6g}" euler="0 0 {T.get("heading_deg",0.0):.6g}" contype="3" conaffinity="3" rgba="{_f(pal["tower"])}"/>'
 for i,o in enumerate(w.get('obstacles',[])):
  extra+=obstacle_xml(f'obs{i}',o)
 return mods,boxes,params,extra,spawn

def obstacle_xml(name,o):
 """Static clutter: 'chair' (4 legs r 12 mm, seat 0.4 m square at 0.45 m), 'table' (4 legs 'leg' wide, square or
 'round', under a top of 'size'), 'bag' (a box of the given size) or 'post' (a cylinder). All collide with robots and
 boxes; the lidar sees the legs."""
 k,c=o['kind'],_f(o.get('rgba',(.3,.3,.3,1)));x,y,h=o['x'],o['y'],math.radians(o.get('heading_deg',0.0))
 g=f'contype="3" conaffinity="3" rgba="{c}"'
 if k=='chair':
  s=o.get('size',(0.40,0.40,0.45));lx,ly=s[0]/2-0.02,s[1]/2-0.02;out=''
  for j,(u,v) in enumerate(((lx,ly),(lx,-ly),(-lx,ly),(-lx,-ly))):
   out+=f'<geom name="{name}_leg{j}" type="cylinder" size="0.012 {s[2]/2:.6g}" pos="{x+u*math.cos(h)-v*math.sin(h):.6g} {y+u*math.sin(h)+v*math.cos(h):.6g} {s[2]/2:.6g}" {g}/>'
  return out+f'<geom name="{name}_seat" type="box" size="{s[0]/2:.6g} {s[1]/2:.6g} 0.01" pos="{x:.6g} {y:.6g} {s[2]+0.01:.6g}" euler="0 0 {math.degrees(h):.6g}" {g}/>'
 if k=='table':
  s,lw=o.get('size',(1.2,0.6,0.72)),o.get('leg',0.045);lx,ly=s[0]/2-lw,s[1]/2-lw;out=''
  for j,(u,v) in enumerate(((lx,ly),(lx,-ly),(-lx,ly),(-lx,-ly))):
   p=f'pos="{x+u*math.cos(h)-v*math.sin(h):.6g} {y+u*math.sin(h)+v*math.cos(h):.6g} {s[2]/2:.6g}"'
   out+=(f'<geom name="{name}_leg{j}" type="cylinder" size="{lw/2:.6g} {s[2]/2:.6g}" {p} {g}/>' if o.get('round') else
         f'<geom name="{name}_leg{j}" type="box" size="{lw/2:.6g} {lw/2:.6g} {s[2]/2:.6g}" {p} euler="0 0 {math.degrees(h):.6g}" {g}/>')
  return out+f'<geom name="{name}_top" type="box" size="{s[0]/2:.6g} {s[1]/2:.6g} 0.012" pos="{x:.6g} {y:.6g} {s[2]+0.012:.6g}" euler="0 0 {math.degrees(h):.6g}" {g}/>'
 if k=='bag':
  s=o.get('size',(0.30,0.15,0.35))
  return f'<geom name="{name}_bag" type="box" size="{s[0]/2:.6g} {s[1]/2:.6g} {s[2]/2:.6g}" pos="{x:.6g} {y:.6g} {s[2]/2:.6g}" euler="0 0 {math.degrees(h):.6g}" {g}/>'
 if k=='post':
  r_,hg=o.get('size',(0.025,0.72))
  return f'<geom name="{name}_post" type="cylinder" size="{r_:.6g} {hg/2:.6g}" pos="{x:.6g} {y:.6g} {hg/2:.6g}" {g}/>'
 raise ValueError(f'obstacle kind {k}')

def seams_xml(w):
 """A tiled floor's seams (w['floor']: tile_m, origin, seam_mm per line along x then y): each a low rounded ridge, the
 top of a 5 mm capsule lying in the floor, as wide as a tile edge and without a square corner for a wheel to catch."""
 f=w.get('floor')
 if not f:return ''
 sx,sy=w['arena']['size'];t=f['tile_m'];R_=0.005;a='contype="1" conaffinity="1" priority="1" condim="4" friction="0.6 0.002 0.0001" rgba=".6 .6 .6 1"';out=''
 for axis,(size,other,o,hs) in enumerate(((sx,sy,f['origin'][0],f['seam_mm'][0]),(sy,sx,f['origin'][1],f['seam_mm'][1]))):
  for k,h in enumerate(hs):
   c=-size/2+o+k*t
   if h<=0.01 or abs(c)>=size/2-0.01:continue
   z=h/1000-R_;e=other/2-0.01
   p=(f'{c:.5g} {-e:.5g} {z:.6g} {c:.5g} {e:.5g} {z:.6g}' if axis==0 else f'{-e:.5g} {c:.5g} {z:.6g} {e:.5g} {c:.5g} {z:.6g}')
   out+=f'<geom name="seam{axis}_{k}" type="capsule" size="{R_}" fromto="{p}" {a}/>'
 return out

def build_world(w,extra='',extra_assets=''):
 """Model and data for a world dict, with its appearance and camera mounting errors applied. Returns m, d, spawn.
 extra / extra_assets: more worldbody / asset XML (e.g. a calibration sheet on the floor)."""
 mods,boxes,params,xml,spawn=world_scene(w)
 m,d=build(mods,boxes,params=params,weld_docked=False,extra=xml+seams_xml(w)+extra,extra_assets=extra_assets)
 apply_appearance(m,w.get('appearance'))
 for r,c in (w.get('robots') or {}).items():
  if c.get('camera_error_deg'):rotate_camera(m,f'{r.upper()}_camera',c['camera_error_deg'])
 mujoco.mj_forward(m,d)
 return m,d,spawn

def apply_appearance(m,a):
 """Lighting and floor colour of a world (visual only): light diffuse/ambient/direction, headlight, floor rgba."""
 if not a:return
 L=a.get('light') or {}
 if m.nlight and L:
  m.light_type[0]=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL          # room lighting: even over the whole arena
  m.light_castshadow[0]=0                                          # its shadow map dots the floor with artefacts
  if 'diffuse' in L:m.light_diffuse[0]=L['diffuse']
  if 'ambient' in L:m.light_ambient[0]=L['ambient']
  if 'dir' in L:v=np.asarray(L['dir'],float);m.light_dir[0]=v/np.linalg.norm(v)
 if 'headlight' in a:m.vis.headlight.ambient[:]=a['headlight'];m.vis.headlight.diffuse[:]=[x*0.5 for x in a['headlight']]
 if 'floor_rgba' in a:m.geom_rgba[m.geom('floor').id]=a['floor_rgba']

def rotate_camera(m,name,rpy_deg):
 """Mounting error: turn a camera by (roll, pitch, yaw) deg about its own axes (x right, y up, z backwards)."""
 q=np.empty(4);mujoco.mju_euler2Quat(q,np.radians([rpy_deg[1],rpy_deg[2],-rpy_deg[0]]),'XYZ')   # pitch about x, yaw about y, roll about -z
 c=m.camera(name).id;out=np.empty(4);mujoco.mju_mulQuat(out,m.cam_quat[c],q);m.cam_quat[c]=out

LIDAR_NOISE,LIDAR_RES=0.010,0.015   # RPLIDAR C1 datasheet: accuracy +-30 mm (~3 sigma), resolution 15 mm

def lidar_dirs(n,yaw_err_deg=0.0,cone_deg=0.0):
 """C1 beam directions in its site frame (laser x = -x_module), n per turn from -pi, with the unit's zero error and its
 scan-field flatness: every beam leaves cone_deg above (+) or below the plane (datasheet: 0-1.5 deg)."""
 a=np.linspace(-math.pi,math.pi,n,endpoint=False)+math.radians(yaw_err_deg);c=math.radians(cone_deg)
 return np.stack([-np.cos(a)*math.cos(c),-np.sin(a)*math.cos(c),np.full(n,math.sin(c))],1)

def lidar_ranges(dist,rng,noise=LIDAR_NOISE,res=LIDAR_RES,dropout=0.0,rmin=0.05):
 """Ray hits (m; < 0: none) -> what the C1 reports: noise, whole resolution steps, dropped returns; inf for none."""
 r=dist+rng.normal(0.0,noise,len(dist))
 if res:r=np.round(r/res)*res
 return np.where((dist<0)|(r<rmin)|(rng.random(len(dist))<dropout),np.inf,r)

def camera_model(img,rng,c):
 """A clean render -> what the OV5647 delivers: blur (defocus), exposure gain, white balance, read + shot noise.
 c: dict(blur px, gain, wb (r, g, b), noise (8-bit levels), shot); missing keys leave the image as rendered."""
 if not c:return img
 import cv2
 x=img.astype(np.float32)
 if c.get('blur',0)>0:x=cv2.GaussianBlur(x,(0,0),c['blur'])
 x*=np.float32(c.get('gain',1.0))*np.asarray(c.get('wb',(1,1,1)),np.float32)
 n,k=c.get('noise',0.0),c.get('shot',0.0)
 if n>0 or k>0:x+=rng.standard_normal(x.shape,dtype=np.float32)*np.sqrt(np.float32(n*n)+np.float32(k)*np.maximum(x,0))
 return np.clip(x+0.5,0,255).astype(np.uint8)

def scene(modules,boxes=(),params=None,weld_docked=True,extra='',extra_assets=''):
 """modules: list of (name, x). boxes: list of box_xml strings. Docked neighbours (x differs by
 PITCH) are welded when weld_docked (hook contact is studied separately)."""
 P=dict(DEFAULT,**(params or {}))
 modules=[(t[0],t[1],t[2] if len(t)>2 else 0.0,t[3] if len(t)>3 else 0.0) for t in modules]   # (name, x, y, yaw)
 mods={m for m,*_ in modules}
 meshes=[]
 for tag,bd in BODIES['bodies'].items():
  if bd['module'] not in {module_type(m) for m in mods}:continue
  meshes.append(f'<mesh name="{bd["visual"][:-4]}" file="{bd["visual"]}"/>')
  for p in bd['collision']:meshes.append(f'<mesh name="{p["file"][:-4]}" file="{p["file"]}"/>')
 acts=[]
 for m,*_ in modules:
  for side in ('L','R'):
   acts.append(f'<general name="{m}_drive_{side}" joint="{m}_wheel_{side}" ctrlrange="-1 1" ctrllimited="true" '
               f'gainprm="{MOTOR["stall_Nm"]:.6g}" biastype="affine" biasprm="0 0 {-MOTOR["stall_Nm"]/MOTOR["no_load_rad_s"]:.6g}"/>')
  for part in ('gate','hook'):
   if f'{module_type(m)}_{part}' in BODIES['bodies'] and (part=='hook' or module_type(m) in GATE_RANGE):
    acts.append(f'<position name="{m}_{part}" joint="{m}_{part}" kp="{SERVO["kp"]}" forcerange="{-SERVO["torque_Nm"]:.6g} {SERVO["torque_Nm"]:.6g}" forcelimited="true"/>')
 tex=[f'<texture name="tag{TAGS[m]}" type="2d" file="tag36h11_{TAGS[m]}.png"/><material name="tag{TAGS[m]}" texture="tag{TAGS[m]}" rgba="1 1 1 1" specular="0" shininess="0"/>' for m in mods if m in TAGS]
 sens=[f'<gyro name="{m}_gyro" site="{m}_imu"/><accelerometer name="{m}_accel" site="{m}_imu"/>' for m,*_ in modules]
 eq=[];exc=[]
 if weld_docked:
  xs=sorted(modules,key=lambda t:t[1])
  for (a,xa,*_),(b,xb,*_) in zip(xs,xs[1:]):
   if abs(xb-xa-PITCH)<1e-6:
    eq.append(f'<weld body1="{a}" body2="{b}" relpose="{PITCH} 0 0 1 0 0 0" solref="0.002 1"/>')
    exc.append(f'<exclude body1="{a}" body2="{b}"/>')   # faces touch at the joint plane; contact would fight the weld
 return f'''<mujoco model="mascot">
<compiler angle="degree" meshdir="{A}" texturedir="{A}" autolimits="true"/>
<option timestep="{P['timestep']}" integrator="implicitfast" cone="elliptic" impratio="5"/>
<size memory="64M"/>
<default>
 <geom solref="0.002 1" solimp="0.95 0.99 0.0005"/>
 <joint solreffriction="0.002 1" solimpfriction="0.95 0.99 0.0005"/><!-- gearbox friction holds like a contact: at the
  default softness a parked train crept 1-3 mm off a 1 mm floor seam in 12 s, even with its wheels jammed -->
 <default class="vis"><geom type="mesh" contype="0" conaffinity="0" group="1"/></default>
 <default class="col"><geom type="mesh" contype="3" conaffinity="2" group="3" friction="{P['mu_robot_box']} 0.005 0.0001" rgba=".9 .3 .3 .3"/></default>
 <default class="skid"><geom type="sphere" size="0.015" contype="1" conaffinity="0" priority="2" friction="{P['mu_skid']} 0.001 0.0001" group="3"/></default>
 <default class="wheel"><geom type="cylinder" contype="1" conaffinity="0" priority="2" condim="4" friction="{P['mu_wheel']} 0.002 0.0001" group="3" rgba=".1 .1 .1 .4"/></default>
 <default class="box"><geom contype="3" conaffinity="3" condim="4" friction="{P['mu_robot_box']} 0.002 0.0001" rgba=".78 .62 .38 1"/></default>
</default>
<visual><global offwidth="1920" offheight="1440"/><map znear="0.005" zfar="40"/></visual>
<statistic extent="1" center="0 0 0.1"/>
<asset>{''.join(meshes)}{''.join(tex)}{extra_assets}</asset>
<worldbody>
 <light pos="0 0 3" dir="0 0 -1"/>
 <geom name="floor" type="plane" size="{P['floor_half_m']} {P['floor_half_m']} .01" contype="1" conaffinity="1" priority="1" condim="4" friction="{P['mu_box_floor']} 0.002 0.0001" rgba=".85 .85 .82 1"/>
 {''.join(module_xml(m,x,yaw=yw,y=y,funnel_ext=P['funnel_ext_m'],socket=P['socket']) for m,x,y,yw in modules)}
 {''.join(boxes)}
 {extra}
</worldbody>
<actuator>{''.join(acts)}</actuator>
<equality>{''.join(eq)}</equality>
<contact>{''.join(exc)}</contact>
<sensor>{''.join(sens)}</sensor>
</mujoco>'''

ROCKER_Z=0.003   # module contact pieces reaching below this are the CAD rockers (tip z 0.5 mm; walls start at z 7)

def build(*a,**k):
 m=mujoco.MjModel.from_xml_string(scene(*a,**k))
 # The lower plates carry the rocker skids, so their contact pieces hold the rockers a second time. On the floor the
 # skid spheres stand for them (skid friction); the pieces would drag with the floor's box friction. They keep touching
 # boxes, walls and robots (contype 2), not the floor or floor strips (contype 1).
 for g in range(m.ngeom):
  if m.geom_type[g]!=mujoco.mjtGeom.mjGEOM_MESH or m.geom_contype[g]!=3 or m.body_parentid[m.geom_bodyid[g]]!=0:continue
  i=m.geom_dataid[g];v=m.mesh_vert[m.mesh_vertadr[i]:m.mesh_vertadr[i]+m.mesh_vertnum[i]]
  R=np.empty(9);mujoco.mju_quat2Mat(R,m.geom_quat[g])
  if (v@R.reshape(3,3)[2]).min()+m.geom_pos[g][2]<ROCKER_Z:m.geom_contype[g]=2
 return m,mujoco.MjData(m)

MESH_PART={p['file'][:-4]:p['part'] for bd in BODIES['bodies'].values() for p in bd['collision']}
FLOOR_LOG={}   # robot geoms that touched the floor (anything but wheels and skids): body -> [samples, deepest mm]

def floor_geoms(m):return {g for g in range(m.ngeom) if (m.geom(g).name or '').startswith('floor')}

def floor_check(m,d,fl=None):
 """Record contacts between the floor and robot contact geoms. Chassis, gates and hooks collide with the
 floor (contype 3), so a wall or gate dragging on the floor is simulated, not ignored. fl: floor_geoms(m), found once
 by the caller (finding them takes 2.8 ms: every 20 steps, 20 % on top of the physics)."""
 fl=floor_geoms(m) if fl is None else fl
 for i in range(d.ncon):
  c=d.contact[i];g=c.geom2 if c.geom1 in fl else c.geom1 if c.geom2 in fl else None
  if g is None or m.geom_contype[g]!=3 or m.geom_group[g]!=3:continue
  mid=m.geom_dataid[g];b=MESH_PART.get(m.mesh(mid).name,m.body(m.geom_bodyid[g]).name) if mid>=0 else m.body(m.geom_bodyid[g]).name+' (primitive)'
  r=FLOOR_LOG.setdefault(b,[0,0.0]);r[0]+=1;r[1]=max(r[1],round(-c.dist*1000,3))

class Driver:
 """Differential-drive and servo commands with the servo slew limit applied (speed: per-servo factor on it)."""
 def __init__(s,m,d):
  s.m,s.d=m,d;s.target={};s.speed={};s._k=0;s.floor=floor_geoms(m)
 def drive(s,mod,left,right):
  s.d.ctrl[s.m.actuator(f'{mod}_drive_L').id]=left;s.d.ctrl[s.m.actuator(f'{mod}_drive_R').id]=right
 def servo(s,name,deg):s.target[name]=math.radians(deg)
 def step(s,n=1):
  for _ in range(n):
   for name,t in s.target.items():
    i=s.m.actuator(name).id;c=s.d.ctrl[i];dmax=SERVO['speed_rad_s']*s.speed.get(name,1.0)*s.m.opt.timestep
    s.d.ctrl[i]=c+max(-dmax,min(dmax,t-c))
   mujoco.mj_step(s.m,s.d);s._k+=1
   if s._k%20==0:floor_check(s.m,s.d,s.floor)
 def run(s,seconds,cb=None,every=0.01):
  n=int(round(seconds/s.m.opt.timestep));k=max(1,int(round(every/s.m.opt.timestep)))
  for i in range(n):
   s.step()
   if cb and i%k==0:cb(s)

def pose(m,d,body):
 b=m.body(body).id;q=d.xquat[b];p=d.xpos[b]
 yaw=math.atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]**2+q[3]**2))
 pitch=math.asin(max(-1,min(1,2*(q[0]*q[2]-q[3]*q[1]))));roll=math.atan2(2*(q[0]*q[1]+q[2]*q[3]),1-2*(q[1]**2+q[2]**2))
 return p.copy(),yaw,pitch,roll

def contact_forces(m,d,geom_filter):
 """Sum of normal force for contacts whose geom pair satisfies geom_filter(g1,g2)."""
 f=np.zeros(6);tot=0.0
 for i in range(d.ncon):
  c=d.contact[i]
  if geom_filter(c.geom1,c.geom2):
   mujoco.mj_contactForce(m,d,i,f);tot+=f[0]
 return tot
