from pathlib import Path
import json,sys,hashlib,struct
O=Path(__file__).resolve().parents[1]
import cadlib as B
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Shape
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.BRepCheck import BRepCheck_Analyzer
def drop_degenerate(path):
 """OCP 8.0.1 sometimes emits a triangle with a repeated vertex, which leaves the STL open: drop those."""
 b=path.read_bytes();n=struct.unpack_from('<I',b,80)[0];keep=[]
 for i in range(n):
  rec=b[84+50*i:134+50*i];v=[tuple(round(x,5) for x in struct.unpack_from('<3f',rec,12+12*k)) for k in range(3)]
  if len(set(v))==3:keep.append(rec)
 if len(keep)<n:path.write_bytes(b[:80]+struct.pack('<I',len(keep))+b''.join(keep))
M=json.loads((O/'model-index.json').read_text());S=O/'MASCOT.step';assert hashlib.sha256(S.read_bytes()).hexdigest()==M['source_step_sha256']
folder=O/'stl';folder.mkdir(exist_ok=True);rows=[]
for n,q in M['parts'].items():
 f=O/'cache'/(n+'.brep')
 if q['kind']!='PRINT':continue
 s=TopoDS_Shape();assert BRepTools.Read_s(s,str(f),BRep_Builder());assert BRepCheck_Analyzer(s).IsValid() and B.n_solids(s)==1
 bb=B.bounds(s);s=B.move(s,dx=-bb[0],dy=-bb[1],dz=-bb[2]);BRepMesh_IncrementalMesh(s,.08,False,.3,True)
 wr=StlAPI_Writer();wr.ASCIIMode=False;out=folder/(n+'.stl');assert wr.Write(s,str(out));drop_degenerate(out);rows.append(dict(name=n,module=q['module'],file=out.relative_to(O).as_posix(),sha256=hashlib.sha256(out.read_bytes()).hexdigest(),size_mm=[bb[i+3]-bb[i] for i in range(3)],one_connected_solid=True,print_orientation_qualified=False,manufacturing_release=False))
(O/'print-manifest.json').write_text(json.dumps(dict(source_step_sha256=M['source_step_sha256'],printed_count=len(rows),printed_per_module=M['printed_per_module'],files=rows,excludes=['lion housing','unselected harness clips if needed'],manufacturing_release=False),indent=2))
print('Exported',len(rows),'STLs')
