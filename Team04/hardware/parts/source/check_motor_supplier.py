"""Supplier STEP overlay audit; does not replace baseline geometry."""
from pathlib import Path
import sys,json,hashlib
O=Path(__file__).resolve().parents[2];sys.path.insert(0,str(O/'cad/source'))
import cadlib as B
from step_io import read_parts
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Shape
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.TopoDS import TopoDS
j=json.loads((O/'cad/model-index.json').read_text());q=j['parts']
p=next((O/'parts/research').rglob('*.STEP'));raw=read_parts(p)[0]['shape']
P={}
for n in q:
 sh=TopoDS_Shape();assert BRepTools.Read_s(sh,str(O/'cad/cache'/f'{n}.brep'),BRep_Builder());P[n]=sh
for label,sh in [('supplier',raw),('reference',P['HEAD_N20_12V_EN_REF_1'])]:
 ex=TopExp_Explorer(sh,TopAbs_FACE);v=[]
 while ex.More():
  f=TopoDS.Face(ex.Current());s=BRepAdaptor_Surface(f)
  if s.GetType()==GeomAbs_Cylinder:
   c=s.Cylinder();v.append([round(c.Radius(),5),list(c.Location().Coord()),list(c.Axis().Direction().Coord()),B.bounds(f)])
  ex.Next()
 print(label,'shaft-like cylinders',[x for x in v if 1.4<x[0]<1.6])
# Supplier shaft shoulder at Y24.13 and shaft tip at Y34.30 (matches official 2D).
# Baseline shoulder Y95, shaft axis X75 Z30. Roll 180deg about shaft to align D flat +Z.
# -y side is a proper 180deg rotation about Z, not a reflection. Surface-only input cannot support volume collision assertions.
rows=[]
for mod,x in [('HEAD',0),('CHEST',150),('ABDOMEN',300)]:
 for side in [1,-1]:
  sh=B.rot(raw,(0,0,0),(0,1,0),180)
  sh=B.move(sh,74.99970347557866,70.87,30.00021885031502)
  if side<0:sh=B.rot(sh,(75,0,30),(0,0,1),180)
  sh=B.move(sh,x,0,0);bb=B.bounds(sh);hits=[]
  for n,r in q.items():
   if r['module']!=mod or r['kind']=='RESERVE' or n==f'{mod}_N20_12V_EN_REF_{side}':continue
   b=r['bounds_mm']
   if not all(min(bb[k+3],b[k+3])-max(bb[k],b[k])>1e-5 for k in range(3)):continue
   hits.append(dict(part=n,status='overlapping bounding boxes only; not a collision result'))
  rows.append(dict(module=mod,side=side,bounds_mm=bb,bbox_candidates=hits));print(mod,side,'bbox candidates',len(hits))
report=dict(source_step_sha256=j['source_step_sha256'],supplier_step_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),source_url='https://files.waveshare.com/wiki/DCGM-N20-12V-EN-200RPM/DCGM-N20-12V-EN-200RPM-3D.zip',supplier_solid_count=B.n_solids(raw),supplier_bounds_mm=B.bounds(raw),solid_interference_test_performed=False,manufacturing_release=False,scope='Supplier file contains zero solids. Bounds only; Boolean volume on these surfaces is not a valid collision result. Overlay aligns drawing gearbox shoulder Y24.13 with baseline Y95 and D flat +Z, at existing axle X75/Z30. Cable and accessory bracket are not included. ZIP inner filename is GM12-N20-BBR-298-10D, not the purchasing SKU; manufacturer linked it from the exact product wiki. SKU/gear-ratio identity is not independently certified.',rows=rows)
(O/'parts/research/motor-supplier-overlay.json').write_text(json.dumps(report,indent=2)+'\n')
