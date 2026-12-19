"""Check exported meshes; conform only a collinear split edge, never fill an area hole.

OCC can tessellate a planar boundary as A-C on one face and A-B-C on its
neighbour. Split the existing adjacent triangle at B within 0.00005 mm.
No new vertex, projected vertex, surface patch, or changed STEP is introduced.
"""
from pathlib import Path
from collections import defaultdict, Counter
import struct, math, json, hashlib

O=Path(__file__).resolve().parents[1]
TOL=0.00005
def norm(v):return math.sqrt(sum(x*x for x in v))
def sub(a,b):return tuple(x-y for x,y in zip(a,b))
def cross(a,b):return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
def key(v):return tuple(round(x,5) for x in v)
def adjacency(tris):
 d=defaultdict(list)
 for i,t in enumerate(tris):
  for j in range(3):d[tuple(sorted((key(t[j]),key(t[(j+1)%3]))))].append((i,j))
 return d
def load(p):
 b=p.read_bytes();n=struct.unpack_from('<I',b,80)[0]
 assert len(b)==84+50*n, 'Not binary STL: '+str(p)
 return [tuple(tuple(q[j:j+3]) for j in (3,6,9)) for q in
         (struct.unpack_from('<12fH',b,84+50*i) for i in range(n))]
def write(p,tris):
 out=bytearray(b'Wushi R36 conforming OCC mesh; collinear edge split only'.ljust(80,b' '))
 out.extend(struct.pack('<I',len(tris)))
 for t in tris:
  v=cross(sub(t[1],t[0]),sub(t[2],t[0]));n=norm(v);v=tuple(x/n for x in v) if n else (0,0,0)
  out.extend(struct.pack('<12fH',*v,*t[0],*t[1],*t[2],0))
 tmp=p.with_suffix('.pending.stl');tmp.write_bytes(out);tmp.replace(p)
def inspect(p,repair=True):
 tris=load(p)
 collapsed=[t for t in tris if norm(cross(sub(t[1],t[0]),sub(t[2],t[0])))<1e-10]
 if collapsed:
  tris=[t for t in tris if norm(cross(sub(t[1],t[0]),sub(t[2],t[0])))>=1e-10]
  write(p,tris)
 a=adjacency(tris);boundary=[e for e,refs in a.items() if len(refs)==1]
 repair_info=None
 if repair and len(boundary)==3 and len(set(sum((list(e) for e in boundary),[])))==3:
  edge=max(boundary,key=lambda e:norm(sub(*e)));third=next(v for e in boundary for v in e if v not in edge)
  # Work with original float32 coordinates, not rounded keys.
  lookup={key(v):v for t in tris for v in t};A,C=map(lookup.get,edge);B=lookup[third]
  ac=sub(C,A);ab=sub(B,A);u=sum(x*y for x,y in zip(ab,ac))/sum(x*x for x in ac)
  dev=norm(cross(ab,ac))/norm(ac)
  assert 0<u<1 and dev<TOL, 'Non-collinear real opening; do not auto-heal: '+str(p)
  idx,j=a[edge][0];t=tris[idx];v0,v1,v2=t[j],t[(j+1)%3],t[(j+2)%3]
  tris[idx]=(v0,B,v2);tris.append((B,v1,v2))
  repair_info={'operation':'split existing long edge at existing collinear vertex','max_deviation_mm':dev,'new_vertices':0,'new_surface_patch':False}
  write(p,tris);a=adjacency(tris)
 bad=[e for e,r in a.items() if len(r)!=2];orientation_errors=0
 neighbours=defaultdict(set)
 for e,refs in a.items():
  if len(refs)!=2:continue
  (i,j),(k,l)=refs
  if key(tris[i][j])!=key(tris[k][(l+1)%3]):orientation_errors+=1
  neighbours[i].add(k);neighbours[k].add(i)
 todo=set(range(len(tris)));components=0;component_volumes=[]
 while todo:
  components+=1;chunk={todo.pop()};pending=list(chunk)
  while pending:
   for i in neighbours[pending.pop()]:
    if i in todo:todo.remove(i);pending.append(i);chunk.add(i)
  component_volumes.append(sum(sum(x*y for x,y in zip(tris[i][0],cross(tris[i][1],tris[i][2])))/6 for i in chunk))
 zero=sum(norm(cross(sub(t[1],t[0]),sub(t[2],t[0])))<1e-10 for t in tris)
 return dict(part=p.stem,triangles=len(tris),connected_surface_components=components,
  component_signed_volumes_mm3=component_volumes,
  positive_outer_components=sum(v>0 for v in component_volumes),
  negative_internal_cavity_components=sum(v<0 for v in component_volumes),
  nonmanifold_or_boundary_edges=len(bad),orientation_errors=orientation_errors,degenerate_triangles=zero,
  passed=not bad and sum(v>0 for v in component_volumes)==1 and not orientation_errors and not zero,
  removed_zero_area_triangles=len(collapsed),repair=repair_info,sha256=hashlib.sha256(p.read_bytes()).hexdigest())

if __name__=='__main__':
 old=O/'verification/stl-integrity.json'
 previous={r['part']:r for r in json.loads(old.read_text())['rows']} if old.exists() else {}
 rows=[inspect(p,repair=True) for p in sorted((O/'stl').glob('*.stl'))]
 for r in rows:
  prior=previous.get(r['part'],{})
  if not r['repair'] and prior.get('sha256')==r['sha256']:r['repair']=prior.get('repair')
 report=dict(source_step_sha256=json.loads((O/'model-index.json').read_text())['source_step_sha256'],
  vertex_match_precision_mm=0.00001,collinear_tolerance_mm=TOL,checks=len(rows),pass_=all(r['passed'] for r in rows),rows=rows,
  manufacturing_release=False,scope='Closed oriented manifold meshes with one positive outer component. Closed negative internal void surfaces are permitted: the separate STEP audit establishes one connected valid solid per PRINT. Does not qualify printer, supports, tolerance or strength.')
 (O/'verification/stl-integrity.json').write_text(json.dumps(report,indent=2))
 assert report['pass_'], 'Mesh integrity failure'
 print('STL integrity:',len(rows),'passed')

 if report['pass_']:
  manifest=O/'print-manifest.json';j=json.loads(manifest.read_text());by_name={r['part']:r for r in rows}
  for r in j['files']:r['sha256']=by_name[r['name']]['sha256']
  manifest.write_text(json.dumps(j,indent=2))
