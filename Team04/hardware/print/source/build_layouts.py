"""Build generic 3MF layouts, not sliced machine files. No mesh edits or scaling."""
from pathlib import Path
import json, struct, hashlib, zipfile, math
import xml.etree.ElementTree as E
from collections import defaultdict
import numpy as np
from PIL import Image, ImageDraw
O=Path(__file__).resolve().parents[1]; R=O.parent/'cad'
M=json.loads((R/'print-manifest.json').read_text()); P=json.loads((O/'layout/preliminary-fit.json').read_text())
BED=P['square_plate_mm']
NS='http://schemas.microsoft.com/3dmanufacturing/core/2015/02'
E.register_namespace('',NS)
def tag(s):return '{'+NS+'}'+s
I=np.eye(3,dtype=int); RX=np.array([[1,0,0],[0,0,-1],[0,1,0]]); RZ=np.array([[0,-1,0],[1,0,0],[0,0,1]])
def read(p):
 b=p.read_bytes();n=struct.unpack_from('<I',b,80)[0];assert len(b)==84+50*n
 return np.array([struct.unpack_from('<12fH',b,84+50*i)[3:12] for i in range(n)]).reshape(-1,3,3)
def volume(t):return float(np.einsum('ij,ij->i',t[:,0],np.cross(t[:,1],t[:,2])).sum()/6)
def contact(t,axis,upper):
 v=t[:,:,axis];limit=v.max() if upper else v.min(); mask=np.all(abs(v-limit)<1e-5,axis=1)
 return float(np.linalg.norm(np.cross(t[mask,1]-t[mask,0],t[mask,2]-t[mask,0]),axis=1).sum()/2)
def rotation(n,t):
 if 'upper_base' in n:return I,'roof underside down (flat)'
 if 'gate_hinge' in n:return I,'spine bottom face down'
 if '_lower_L' in n:return RX,'inner passage wall down'
 if '_lower_R' in n:return RX.T,'inner passage wall down'
 if 'gate_flap' in n:
  # Mapping X to vertical, preserving orientation; choose greater extremal planar contact.
  a=np.array([[0,1,0],[0,0,1],[1,0,0]])
  return (np.diag([1,-1,-1])@a if contact(t,0,True)>contact(t,0,False) else a),'flap flat'
 if 'direct_hook' in n:return (RX.T if contact(t,1,True)>contact(t,1,False) else RX),'hook broad side down'
 if 'motor_cap' in n:return (np.diag([1,-1,-1]) if contact(t,2,True)>contact(t,2,False) else I),'larger extremal flat face down'
 return I,'original vertical axis'
def indexed(t):
 vs=[];ids={};fs=[]
 for tri in t:
  face=[]
  for v in tri:
   k=tuple(v)
   if k not in ids:ids[k]=len(vs);vs.append(k)
   face.append(ids[k])
  fs.append(face)
 return vs,fs

def topology(t):
 edges=defaultdict(list)
 for tri in t:
  k=[tuple(round(float(x),5) for x in v) for v in tri]
  for a,b in zip(k,k[1:]+k[:1]):edges[tuple(sorted((a,b)))].append((a,b))
 bad=sum(len(v)!=2 for v in edges.values()); flips=sum(len(v)==2 and v[0]!=(v[1][1],v[1][0]) for v in edges.values())
 return dict(boundary_or_nonmanifold_edges=bad,inconsistent_edges=flips)

(O/'layout').mkdir(exist_ok=True)
report=dict(source_step_sha256=M['source_step_sha256'],plate_mm=[BED,BED],scale=1,minimum_part_gap_mm=8,minimum_edge_margin_mm=5,sliced=False,manufacturing_release=False,printer_profile=None,maximum_model_height_mm=150,modules=[])
colors=['#86b8dd','#e0ad6b','#81c4b0','#cd99cd','#c9cb7c','#9ba3d9','#edaba4','#a8bac8']
for module,plate,plates,placements in [(m['module'],k,len(m['plates']),pl['placements']) for m in P['modules'] for k,pl in enumerate(m['plates'],1)]:
 model=E.Element(tag('model'),{'unit':'millimeter','{http://www.w3.org/XML/1998/namespace}lang':'en-US'})
 for name,value in [('Title',f"MASCOT {module} plate {plate} of {plates} {BED}mm LAYOUT ONLY"),('Description','Scale 1:1. Unsliced candidate orientations. Roof flat, maximum model height 150 mm. No printer profile, supports or brim. R36 engineering-review geometry, not manufacturing release.')]:E.SubElement(model,tag('metadata'),{'name':name}).text=value
 resources=E.SubElement(model,tag('resources'));build=E.SubElement(model,tag('build')); expected={};rows=[]
 im=Image.new('RGB',(1100,1260),'white');d=ImageDraw.Draw(im);s=3.8;origin=55
 def xy(v):return (origin+float(v[0])*s,origin+(BED-float(v[1]))*s)
 d.rectangle([xy([0,BED]),xy([BED,0])],outline='black',width=3)
 for g in range(20,BED,20):
  d.line([xy([g,0]),xy([g,BED])],fill='#eeeeee');d.line([xy([0,g]),xy([BED,g])],fill='#eeeeee')
 for i,p in enumerate(placements,1):
  n=p['part'];m=next(r for r in M['files'] if r['name']==n);path=R/m['file'];assert hashlib.sha256(path.read_bytes()).hexdigest()==m['sha256']
  t=read(path);a,orientation=rotation(n,t)
  if p['rotate_z_90']:a=RZ@a
  assert round(np.linalg.det(a))==1 and np.array_equal(a@a.T,I)
  out=t@a.T;translation=np.array([*p['xy_mm'],0])-out.min(axis=(0,1));out+=translation
  assert np.allclose(out.max(axis=(0,1))[:2]-out.min(axis=(0,1))[:2],p['size_xy_mm'],atol=0.1), (n,out.max(axis=(0,1))-out.min(axis=(0,1)),p['size_xy_mm'])
  vs,fs=indexed(out);obj=E.SubElement(resources,tag('object'),{'id':str(i),'type':'model','name':n});mesh=E.SubElement(obj,tag('mesh'));vv=E.SubElement(mesh,tag('vertices'));ff=E.SubElement(mesh,tag('triangles'))
  for v in vs:E.SubElement(vv,tag('vertex'),dict(zip('xyz',(format(x,'.17g') for x in v))))
  for f in fs:E.SubElement(ff,tag('triangle'),dict(zip(['v1','v2','v3'],map(str,f))))
  E.SubElement(build,tag('item'),{'objectid':str(i)})
  expected[n]=(out,t)
  row=dict(name=n,source_stl_sha256=m['sha256'],rotation_matrix=a.tolist(),translation_mm=translation.tolist(),orientation=orientation,triangles=len(t),bounds_mm=[out.min(axis=(0,1)).tolist(),out.max(axis=(0,1)).tolist()]);rows.append(row)
  for tri in out:d.polygon([xy(v) for v in tri],fill=colors[(i-1)%len(colors)])
  lo,hi=map(np.array,row['bounds_mm']);d.rectangle([xy([lo[0],hi[1]]),xy([hi[0],lo[1]])],outline='#444444',width=1);d.text(xy([lo[0]+2,hi[1]-2]),str(i),fill='black')
  d.text((55+(i-1)%2*510,1090+(i-1)//2*26),f'{i}. {n}',fill='black')
 d.text((55,20),f"R36D {module} plate {plate}/{plates} | {BED} x {BED} mm | 1:1 | LAYOUT ONLY - NOT SLICED",fill='black')
 d.text((55,1220),'8 mm part gap / 5 mm edge margin. Supports and printer exclusion zones not included.',fill='black')
 preview=O/'layout'/f"{module}-{plate}-layout.png";im.save(preview)
 dest=O/f"MASCOT_{module}_{plate}_{BED}mm.3mf"
 with zipfile.ZipFile(dest,'w',zipfile.ZIP_DEFLATED) as z:
  z.writestr('[Content_Types].xml','<?xml version="1.0"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
  z.writestr('_rels/.rels','<?xml version="1.0"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
  z.writestr('3D/3dmodel.model',E.tostring(model,encoding='utf-8',xml_declaration=True))
 # Independent ZIP/XML readback, indexed geometry and spatial checks.
 with zipfile.ZipFile(dest) as z:
  assert z.testzip() is None;root=E.fromstring(z.read('3D/3dmodel.model'))
 assert root.attrib['unit']=='millimeter'
 objects=root.find(tag('resources')).findall(tag('object'));items=root.find(tag('build')).findall(tag('item'))
 assert len(objects)==len(items)==len(placements);assert {x.attrib['objectid'] for x in items}=={x.attrib['id'] for x in objects}
 assert {x.attrib['name'] for x in objects}==set(expected)
 for obj in objects:
  n=obj.attrib['name'];mesh=obj.find(tag('mesh'));v=np.array([[float(x.attrib[k]) for k in 'xyz'] for x in mesh.find(tag('vertices'))]);f=np.array([[int(x.attrib[k]) for k in ['v1','v2','v3']] for x in mesh.find(tag('triangles'))]);assert f.min()>=0 and f.max()<len(v)
  got=v[f];want,original=expected[n];assert np.array_equal(got,want);assert math.isclose(volume(got),volume(original),rel_tol=1e-8,abs_tol=1e-5)
  topo=topology(got);assert not any(topo.values()),(n,topo)
  lo=got.min(axis=(0,1));hi=got.max(axis=(0,1));assert hi[2]<=150+1e-5;assert abs(lo[2])<1e-7 and min(lo[:2])>=5-1e-5 and max(hi[:2])<=BED-5+1e-5
  next(r for r in rows if r['name']==n).update(readback_exact=True,signed_volume_mm3=volume(got),**topo)
 for j,a in enumerate(rows):
  for b in rows[j+1:]:
   gap=max(b['bounds_mm'][0][k]-a['bounds_mm'][1][k] for k in [0,1]);gap=max(gap,max(a['bounds_mm'][0][k]-b['bounds_mm'][1][k] for k in [0,1]));assert gap>=8-1e-5,(a['name'],b['name'],gap)
 report['modules'].append(dict(module=module,plate=plate,file=str(dest.relative_to(O)),sha256=hashlib.sha256(dest.read_bytes()).hexdigest(),parts=len(rows),passed=True,rows=rows))
 print(dest.name,len(rows),'parts verified',flush=True)
(O/'layout/layout-checks.json').write_text(json.dumps(report,indent=2)+'\n')
