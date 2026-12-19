"""Bundle MuJoCo traces + body display meshes + evidence tables into one HTML replay page.
Writes docs/Sim-Replay.html (full document) and, if a path is given, the body-only
version for publishing. Meshes are model/assets/*_visual.stl as is (no decimation: printed parts exact)."""
from pathlib import Path
import json,base64,sys
import trimesh
O=Path(__file__).resolve().parents[1];A=O/'model/assets';T=O/'model/traces';E=O/'results'
meshes={}
for f in sorted(A.glob('*_visual.stl')):
 tag=f.name[:-11];mod,body=tag.split('_',1);m=trimesh.load(f,force='mesh')
 meshes[tag]=dict(v=base64.b64encode(m.vertices.astype('<f4').tobytes()).decode(),i=base64.b64encode(m.faces.astype('<u4').tobytes()).decode())
traces={}
for f in sorted(T.glob('*.json')):traces[f.stem]=json.loads(f.read_text())
ev={k:json.loads((E/f'{k}.json').read_text()) for k in ('static','drive','tip','load','tipload','funnel-current','funnel-cad','dock-round') if (E/f'{k}.json').exists()}
if (E/'dock-cad.json').exists():ev['dock']=json.loads((E/'dock-cad.json').read_text())
data=json.dumps(dict(meshes=meshes,traces=traces,evidence=ev),separators=(',',':'))
assert '</script' not in data
tpl=(O/'source/replay_template.html').read_text()
body=tpl.replace('/*DATA*/',data)
head,rest=body.split('</style>\n',1)
full='<!doctype html>\n<html lang="ko">\n<head>\n<meta charset="utf-8">\n<meta name="viewport" content="width=device-width, initial-scale=1">\n'+head+'</style>\n</head>\n<body>\n'+rest+'</body>\n</html>\n'
(O/'docs').mkdir(exist_ok=True);(O/'docs/Sim-Replay.html').write_text(full)
if len(sys.argv)>1:Path(sys.argv[1]).write_text(body)
print('replay',len(traces),'traces',round(len(full)/1e6,2),'MB')
