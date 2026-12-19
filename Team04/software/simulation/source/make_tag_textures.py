"""Docking-tag textures for the simulator, from the print files in print/markers.

Each SVG is a 10 x 10 grid of square cells (white border + 8 x 8 AprilTag36h11
code). The cells are copied 1:1 into model/assets/tag36h11_<id>.png, 16 px per
cell, so the simulated tag is the printed tag.
"""
from pathlib import Path
import json,re,struct,zlib
O=Path(__file__).resolve().parents[1];MK=O.parent.parent/'hardware/print/markers';A=O/'model/assets';PX=16

def png(path,rows):
 h=len(rows);w=len(rows[0]);raw=b''.join(b'\x00'+bytes(r) for r in rows)
 def chunk(t,d):return struct.pack('>I',len(d))+t+d+struct.pack('>I',zlib.crc32(t+d)&0xffffffff)
 path.write_bytes(b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('>IIBBBBB',w,h,8,0,0,0,0))+chunk(b'IDAT',zlib.compress(raw,9))+chunk(b'IEND',b''))

for m in json.loads((MK/'marker-manifest.json').read_text())['markers']:
 svg=(MK/f"{m['module']}-inset-AprilTag36h11-ID{m['id']}-11p25mm.svg").read_text()
 cell=[[255]*10 for _ in range(10)]
 for x,y,w in re.findall(r'<rect x="([\d.]+)" y="([\d.]+)" width="([\d.]+)" height="[\d.]+" fill="black"/>',svg):
  assert float(w)==2.5;cell[int(round(float(y)/2.5))][int(round(float(x)/2.5))]=0
 rows=[[cell[r//PX][c//PX] for c in range(10*PX)] for r in range(10*PX)]
 png(A/f"tag36h11_{m['id']}.png",rows);print(m['module'],'ID',m['id'],'->',f"tag36h11_{m['id']}.png")
