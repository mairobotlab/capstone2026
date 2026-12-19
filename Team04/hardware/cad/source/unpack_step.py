"""Unpack the baseline STEP into one BREP per part (cad/cache/<part>.brep).

Every other CAD script and the simulation asset export read this cache. The STEP
is checked against the hash in model-index.json, and each part against its
recorded volume and bounds, so the cache is the same geometry as the index.

    python cad/source/unpack_step.py
"""
from pathlib import Path
import gzip,hashlib,json
from step_io import read_parts
from OCP.BRepTools import BRepTools
O=Path(__file__).resolve().parents[1];STEP=O/'MASCOT.step'
M=json.loads((O/'model-index.json').read_text());Q=M['parts'];SHA=M['source_step_sha256']
if not STEP.exists() or hashlib.sha256(STEP.read_bytes()).hexdigest()!=SHA:STEP.write_bytes(gzip.decompress((O/'MASCOT.step.gz').read_bytes()))
assert hashlib.sha256(STEP.read_bytes()).hexdigest()==SHA,'STEP does not match model-index.json'
cache=O/'cache';cache.mkdir(exist_ok=True);seen=set()
for part in read_parts(STEP):
 n=part['name'];q=Q[n]
 assert abs(part['volume']-q['volume_mm3'])<=max(1e-3,1e-6*abs(q['volume_mm3'])),n
 assert max(abs(a-b) for a,b in zip(part['bounds'],q['bounds_mm']))<0.05,n
 BRepTools.Write_s(part['shape'],str(cache/(n+'.brep')));seen.add(n)
assert seen==set(Q),set(Q)-seen
print('unpacked',len(seen),'parts to',cache)
