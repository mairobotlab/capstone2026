"""Actual HEAD+ABDOMEN cross-module checks after translating ABDOMEN -150mm."""
from pathlib import Path
import json,sys,itertools,hashlib
O=Path(__file__).resolve().parents[1];import cadlib as B
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Shape
m=json.loads((O/'model-index.json').read_text());sha=m['source_step_sha256'];assert hashlib.sha256((O/'MASCOT.step').read_bytes()).hexdigest()==sha
p={}
for n,q in m['parts'].items():
 if q['kind']=='RESERVE' or q['module']=='CHEST':continue
 s=TopoDS_Shape();assert BRepTools.Read_s(s,str(O/'cache'/(n+'.brep')),BRep_Builder())
 if q['module']=='ABDOMEN':s=B.move(s,dx=-150)
 p[n]=(s,B.bounds(s))
left=[n for n in p if m['parts'][n]['module']=='HEAD'];right=[n for n in p if m['parts'][n]['module']=='ABDOMEN'];bad=[]
for a,b in itertools.product(left,right):
 s,u=p[a];t,v=p[b]
 if not all(min(u[i+3],v[i+3])-max(u[i],v[i])>1e-5 for i in range(3)):continue
 vol=B.common_volume(s,t)
 if vol is None or vol>.001:bad.append(dict(a=a,b=b,volume_mm3=vol))
d=dict(source_step_sha256=sha,checks=len(left)*len(right),failures=len(bad),pass_=not bad,intersections=bad,scope='Actual two-module closed pose cross-pairs. Internal module pairs already covered by static-interference.json. Not a docking approach or locking-force qualification.')
(O/'verification/two-module-interference.json').write_text(json.dumps(d,indent=2));print(d)
assert not bad
