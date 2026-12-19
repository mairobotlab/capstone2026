"""Mass, centre of gravity and floor-contact loads per module from the BREP cache (cad/cache).
Purchased-part masses are catalogue or typical values (listed in the output); printed
parts use PLA 1.24 g/cm3 at a stated effective fill. Not a measurement."""
from pathlib import Path
import json,hashlib,sys
import numpy as np
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Shape
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
O=Path(__file__).resolve().parents[1]
M=json.loads((O/'model-index.json').read_text());Q=M['parts'];sha=M['source_step_sha256']
assert hashlib.sha256((O/'MASCOT.step').read_bytes()).hexdigest()==sha
PLA=1.24;STEEL=7.85;FILL=float(sys.argv[1]) if len(sys.argv)>1 else 0.6
# grams; role -> (mass per part, source note)
FIXED={'lidar':(110,'RPLIDAR C1 datasheet, approx'),'pi4':(46,'Raspberry Pi 4B, typical'),'motor_driver':(20,'Cytron MDD3A, typical'),
 'battery':(60,'3S 650 mAh LiPo, typical'),'power_converter':(11,'Hobbywing UBEC 5A, typical'),'motor':(18,'Waveshare N20 encoder motor, listed'),
 'wheel':(20,'60 mm wheel, assumed'),'servo':(14,'A076-B kit servo, MG92B class'),'dock_servo':(14,'A076-B kit servo, MG92B class'),
 'camera':(3,'B0176 camera, listed 3 g'),'servo_wheel':(2,'servo horn, plastic'),'gate_wheel':(2,'servo horn, plastic'),'pi4_connector':(0,'part of Pi mass'),'gate_horn_fastener':(0.5,'horn screw'),'horn_fastener':(0.5,'horn screw'),'imu':(3,'GY-521 board with header, typical')}
MODS={'HEAD':0,'CHEST':150,'ABDOMEN':300}
def centroid(n):
 s=TopoDS_Shape();assert BRepTools.Read_s(s,str(O/'cache'/(n+'.brep')),BRep_Builder())
 g=GProp_GProps();BRepGProp.VolumeProperties_s(s,g);c=g.CentreOfMass();return g.Mass(),np.array([c.X(),c.Y(),c.Z()])
report=dict(source_step_sha256=sha,pla_g_cm3=PLA,effective_fill=FILL,steel_g_cm3=STEEL,purchased_masses_g=FIXED,physical_test=False,modules={})
for m,x0 in MODS.items():
 rows=[];tot=0;mom=np.zeros(3)
 for n,q in Q.items():
  if q['module']!=m or q['kind']=='RESERVE' or n.endswith('UBEC5A_1'):continue
  v,c=centroid(n);c=c-np.array([x0,0,0])
  if q['kind']=='PRINT':g=v/1000*PLA*FILL;src='PLA x fill'
  elif q['kind']=='HARDWARE_REF':g=v/1000*STEEL;src='steel from CAD volume'
  else:g,src=FIXED[q['role']]
  rows.append(dict(part=n,role=q['role'],mass_g=round(g,2),centroid_mm=[round(t,1) for t in c],source=src));tot+=g;mom+=g*c
 cg=mom/tot
 # floor contacts: wheels under the axle, rocker skids at x40 and x110 on both sides (tip line centre |y| 69.5, R36G)
 P=np.array([[75,102.5],[75,-102.5],[40,69.5],[40,-69.5],[110,69.5],[110,-69.5]])
 skid_tip_z=min(Q[m+'_lower_L']['bounds_mm'][2],Q[m+'_lower_R']['bounds_mm'][2])
 b=np.array([tot,tot*cg[0],tot*cg[1]])
 if skid_tip_z>1e-3:
  # Skid tips above the wheel plane: the module rests on both wheels and the skid pair on the
  # side the CG leans to (front pair at x40 if CG is ahead of the axle). Four contacts: rigid-plate statics.
  idx=[0,1,2,3] if cg[0]<75 else [0,1,4,5];A=np.vstack([np.ones(4),P[idx,0],P[idx,1]])
  N=np.zeros(6);N[idx]=np.linalg.lstsq(A,b,rcond=None)[0];support='2 wheels + 2 skids (tips %.1f mm above wheel plane)'%skid_tip_z
  if N[idx].min()<0:          # a skid would have to pull: it lifts off, the module rests on the other three
   idx.pop(int(np.argmin(N[idx])));A=np.vstack([np.ones(3),P[idx,0],P[idx,1]])
   N=np.zeros(6);N[idx]=np.linalg.solve(A,b);support='2 wheels + 1 skid (tips %.1f mm above wheel plane)'%skid_tip_z
 else:
  A=np.vstack([np.ones(6),P[:,0],P[:,1]])
  N=np.linalg.lstsq(A,b,rcond=None)[0];support='6 coplanar contacts, equal stiffness'  # minimum-norm = rigid plate
 # support polygon margins (mm) and forward push force at gate height before pitching over the front edge
 hull=[[75,-102.5],[40,-69.5],[40,69.5],[75,102.5],[110,69.5],[110,-69.5]]
 margins=[]
 for i in range(len(hull)):
  a=np.array(hull[i]);c2=np.array(hull[(i+1)%len(hull)]);d=c2-a;nrm=np.array([d[1],-d[0]])/np.linalg.norm(d)
  margins.append(dict(edge=[hull[i],hull[(i+1)%len(hull)]],cg_inside_margin_mm=round(float(np.dot(cg[:2]-a,nrm)),1)))
 front=margins[1]['cg_inside_margin_mm'];g=9.81      # the x40 edge between the front skids
 report['modules'][m]=dict(total_mass_g=round(tot,1),cg_mm=[round(t,1) for t in cg],support_model=support,skid_tip_z_mm=round(skid_tip_z,2),
  contact_normal_loads_g=dict(wheel_L=round(N[0],1),wheel_R=round(N[1],1),skid_front_L=round(N[2],1),skid_front_R=round(N[3],1),
   skid_rear_L=round(N[4],1),skid_rear_R=round(N[5],1)),
  wheel_share=round((N[0]+N[1])/tot,3),support_polygon_margins=margins,
  forward_push_at_z60_before_pitch_N=round(tot/1000*g*front/60,2),
  forward_push_at_z60_before_pitch_gf=round(tot*front/60,0),parts=rows)
 print(m,'mass %.0f g'%tot,'cg',np.round(cg,1),'loads',np.round(N,0),'wheel share %.2f'%((N[0]+N[1])/tot),'front margin %.1f mm'%front)
(O/'verification/mass-budget.json').write_text(json.dumps(report,indent=1,ensure_ascii=False))
