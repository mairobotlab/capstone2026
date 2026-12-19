"""Build compact display meshes from hash-bound CAD, with explicit prototype overlays.

Display tessellation is never a source for fit/strength tests. Exploded offsets
are explanatory separation, not certified insertion paths.
"""
from pathlib import Path
import base64
import gzip
import hashlib
import json
import sys
import numpy as np
from compact_assembly_display import compact

ROOT = Path(__file__).resolve().parents[3]
CAD = ROOT / 'hardware/cad'
OUT = ROOT / 'hardware/print/easy-assembly'
sys.path.insert(0, str(CAD / 'source'))
import cadlib as B
from build_arrival_candidate import load_brep
from prototype_c1_screw_mount import tilted, HOLES
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRep import BRep_Tool
from OCP.BRepTools import BRepTools
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopoDS import TopoDS
from OCP.TopLoc import TopLoc_Location

MODULES = {'HEAD': 0, 'CHEST': 150, 'ABDOMEN': 300}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def mesh(shape, dx):
    bounds = B.bounds(shape)
    origin = np.array([(bounds[i] + bounds[i+3])/2 for i in range(3)])
    BRepTools.Clean_s(shape)
    BRepMesh_IncrementalMesh(shape, .6, False, .65, True).Perform()
    triangles = []
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        f = TopoDS.Face(ex.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(f, loc)
        if tri is not None:
            tr = loc.Transformation()
            points = np.array([[p.X(), p.Y(), p.Z()] for p in
                               [tri.Node(k).Transformed(tr) for k in range(1, tri.NbNodes() + 1)]]) - origin
            for k in range(1, tri.NbTriangles() + 1):
                ids = list(tri.Triangle(k).Get())
                if f.Orientation() == TopAbs_REVERSED:
                    ids[0], ids[1] = ids[1], ids[0]
                triangles.append(points[np.array(ids) - 1])
        ex.Next()
    points = np.rint(np.array(triangles).reshape(-1, 3) * 50).astype('<i2')
    verts, indices = np.unique(points, axis=0, return_inverse=True)
    faces = indices.reshape(-1, 3)
    faces = faces[(faces[:, 0] != faces[:, 1]) & (faces[:, 0] != faces[:, 2]) & (faces[:, 1] != faces[:, 2])]
    assert len(verts) < 65536
    return {'v': base64.b64encode(verts.astype('<i2').tobytes()).decode(),
            'f': base64.b64encode(faces.astype('<u2').tobytes()).decode()}, len(faces)


def category(name, q):
    role = q['role']
    if role == 'structure_lower_nut' or (role == 'motor_cap_fastener' and '_nut_' in name): return 1
    if role == 'lower_base': return 1
    if role == 'motor' or role in ('motor_cap', 'motor_cap_fastener'): return 3
    if role == 'wheel': return 4
    if role in ('gate','servo','gate_wheel','gate_mount_fastener','gate_bearing_fastener','gate_horn_fastener'): return 5
    if role in ('structure_upper_bolt','structure_upper_nut'): return 6
    if role.startswith('structure_') or 'column' in role: return 2
    if role in ('upper_base', 'dock_servo','servo_wheel','horn_fastener','hook','hook_sleeve','hook_axle','hook_nut','hook_washer','catch','kit_fastener'): return 6
    if role in ('lidar','lidar_plate','lidar_nut','lidar_mount_top','c1_sensor_fastener'): return 8
    return 7


LABELS = {'lower_base':'좌우 하판', 'motor_cap':'모터 출력 캡', 'motor':'Waveshare 구동 모터',
          'wheel':'Pololu 60 mm 바퀴', 'upper_base':'상판', 'servo':'게이트 서보 A076-B 기준',
          'dock_servo':'도킹 서보 A076-B 기준', 'gate':'게이트', 'hook':'도킹 후크',
          'gate_wheel':'게이트 순정 휠', 'servo_wheel':'도킹 순정 휠', 'camera':'B0176 카메라',
          'camera_tape':'카메라 EVA 1 mm 공간', 'motor_driver':'MDD3A 모터 드라이버',
          'battery':'3S 배터리', 'power_converter':'UBEC 공간 · 미보유', 'imu':'IMU · 구매품 외형 미확정',
          'lidar':'RPLIDAR C1', 'lidar_plate':'C1 받침판', 'structure_standoff':'M3×50 금속 기둥',
          'structure_lower_nut':'기둥 하부 M3 너트'}


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    template = Path(__file__).with_name('easy_assembly_fragment.html')
    if '--refresh-fragment' in sys.argv:
        payload = base64.b64encode((OUT / 'compact-display-data.json.gz').read_bytes()).decode()
        fragment = template.read_text().replace('/*MESH_PAYLOAD*/',payload)
        assert len(fragment.encode()) < 1_000_000
        (OUT / 'mascot-assembly.html').write_text(fragment)
        reportpath = OUT / 'view-provenance.json'
        report = json.loads(reportpath.read_text())
        report['source_files_sha256'][str(template.relative_to(ROOT))] = sha(template)
        report['inline_bytes'] = len(fragment.encode())
        reportpath.write_text(json.dumps(report,indent=2)+'\n')
        print('Fragment refreshed from frozen display data',len(fragment.encode()))
        return
    inputs = {}
    def frozen(path, expected=None):
        digest = sha(path)
        if expected is not None: assert digest == expected, path
        inputs[str(path.relative_to(ROOT))] = digest
        return path
    parentdir = CAD / 'prototypes/arrival-fit-candidate'
    meta = json.loads(frozen(parentdir / 'model-index.json').read_text())['parts']
    proof = json.loads(frozen(parentdir / 'combined-verification.json').read_text())
    latestdir = CAD / 'prototypes/arrival-fit-tape-camera'
    latest = json.loads(frozen(latestdir / 'model-index.json').read_text())
    paths, shapes = {}, {}
    for folder in ['motor-can-clamp-p1','mf-column-joint']:
        base = CAD / 'prototypes' / folder
        patch = json.loads(frozen(base / 'replacements.json').read_text())
        for n, q in patch.get('added_parts', {}).items(): paths[n] = base / q['file']
        for n, p in patch['replacements'].items(): paths[n] = base / p
    for n, q in meta.items():
        if q['kind'] == 'PRINT':
            path = latestdir / 'changed-brep' / (n + '.brep')
            paths[n] = path if path.exists() else CAD / 'cache' / (n + '.brep')
            meta[n] = latest['parts'][n]
        elif q['role'] == 'pi_common_layout':
            paths[n] = CAD / 'prototypes/pi45-common-layout/brep/Pi5' / (n + '.brep')
        elif q['role'] == 'c1_sensor_fastener':
            i = int(n.rsplit('_', 1)[1]) - 1
            x, y = HOLES[i]
            shapes[n] = B.move(B.fuse(tilted(B.cylz(x,y,72,1.25,6)), tilted(B.cylz(x,y,69.5,2.5,2.5))), dx=MODULES[q['module']])
        elif n not in paths:
            paths[n] = CAD / 'cache' / (n + '.brep')
    applied = []
    for folder in ['camera-tape-mount', 'easy-column-motor', 'easy-servo-joints', 'stock-servo-fasteners']:
        base = CAD / 'prototypes' / folder
        pp = base / 'replacements.json'
        if not pp.exists(): continue
        patch = json.loads(frozen(pp).read_text())
        for n, p in patch.get('replacements', {}).items():
            paths[n] = base / p
            meta[n].update(patch.get('replacement_metadata', {}).get(n, {}))
        for n in patch.get('removed_parts', []):
            meta.pop(n, None); paths.pop(n, None); shapes.pop(n, None)
        for n, q in patch.get('added_parts', {}).items():
            paths[n] = base / q['file']; meta[n] = dict(q)
        applied.append(folder)
    currentdir = CAD / 'prototypes' / ('easy-assembly-r2' if 'stock-servo-fasteners' in applied else 'easy-assembly-candidate')
    current = json.loads(frozen(currentdir / 'model-index.json').read_text())
    assert {n for n,q in meta.items() if q['kind']=='PRINT'} == set(current['parts'])
    display = {n:q for n,q in meta.items() if q['kind'] != 'RESERVE'}
    geometries, geometry_ids, modules, triangles_total = [], {}, {}, 0
    for mod, dx in MODULES.items():
        rows = []
        for n, q in display.items():
            if q['module'] != mod: continue
            if n not in shapes:
                path = paths[n]
                expected = proof['baseline_cache_sha256'].get(n) if path.parent == CAD / 'cache' else None
                shapes[n] = load_brep(frozen(path, expected))
            geo, count = mesh(shapes[n], dx)
            digest = hashlib.sha256((geo['v'] + geo['f']).encode()).hexdigest()
            if digest not in geometry_ids:
                geometry_ids[digest] = len(geometries); geometries.append(geo)
            role = q['role']; label = LABELS.get(role, n.split('_', 1)[1].replace('_', ' '))
            if role == 'structure_upper_bolt': label = '상판 M3×8 ' + ('접시머리 볼트' if '_CSK_' in n else '소켓머리 볼트')
            if role == 'motor_cap_fastener': label = '모터 캡 ' + ('M3 너트' if '_nut_' in n else 'M3×30 볼트')
            if role == 'hook_axle': label = '후크 축 M3×10 ' + ('소켓머리' if '_SOCKET_' in n else '접시머리')
            if role == 'pi_common_layout': label = 'Raspberry Pi 5 · ' + n.split('_Pi5_', 1)[-1].replace('_',' ')
            group = category(n,q)
            bb = B.bounds(shapes[n]); center = [(bb[i] + bb[i+3])/2 for i in range(3)]; center[0] -= dx
            if q['kind']=='PRINT':
                assert max(abs(a-b) for a,b in zip(bb,current['parts'][n]['bounds_mm'])) < 1e-5
                assert abs(B.volume(shapes[n])-current['parts'][n]['volume_mm3']) < .001
            hw = q['kind'] == 'HARDWARE_REF'
            offset = [0,0,0]
            side = 1 if center[1] >= 0 else -1
            if group == 1: offset = [0, side*18, 0]
            elif group == 3: offset = [0, side*34, 35 if role != 'motor' else 0]
            elif group == 4: offset = [0,side*65,0]
            elif group == 5: offset = [-45 if mod=='HEAD' else 45,0,25]
            elif group == 2: offset = [0,0,42]
            elif group == 6: offset = [0,0,90]
            elif group == 7: offset = [0,0,140]
            elif group == 8: offset = [0,0,190]
            if hw: offset[2] += 12
            if role == 'structure_lower_nut' or (role == 'motor_cap_fastener' and '_nut_' in n): offset = [0,side*18,-18]
            rows.append({'name':n, 'label':label, 'role':role, 'kind':q['kind'], 'g':geometry_ids[digest],
                         'stage':group, 'offset':offset, 'center':center, 'hardware':hw,
                         'note':q.get('note','')[:350]})
            triangles_total += count
        modules[mod] = rows
        print(mod, len(rows), 'display parts', flush=True)
    data = {'modules':modules, 'geometries':geometries, 'scale_mm':.02,
            'applied_prototypes':applied, 'physical_fit_pass':False}
    raw = json.dumps(data, ensure_ascii=False, separators=(',',':')).encode()
    (OUT / 'display-data.json.gz').write_bytes(gzip.compress(raw,compresslevel=9,mtime=0))
    frozen(Path(__file__).with_name('compact_assembly_display.py'))
    data = compact(data)
    compressed = gzip.compress(json.dumps(data,ensure_ascii=False,separators=(',',':')).encode(),compresslevel=9,mtime=0)
    (OUT / 'compact-display-data.json.gz').write_bytes(compressed)
    packed = base64.b64encode(compressed).decode()
    fragment = frozen(template).read_text().replace('/*MESH_PAYLOAD*/', packed)
    print('Display bytes',len(fragment.encode()),'triangles',triangles_total,'unique meshes',len(geometries),flush=True)
    assert len(fragment.encode()) < 1_000_000, 'Inline size must remain below 1 MB'
    (OUT / 'mascot-assembly.html').write_text(fragment)
    report = {'display_only':True, 'physical_fit_pass':False, 'manufacturing_release':False,
              'parent_context_step_sha256':proof['candidate_step_sha256'],
              'tape_camera_printed_step_sha256':latest['source_step_sha256'],
              'current_printed_review_step_sha256':current['source_step_sha256'],
              'current_printed_review_index':str((currentdir/'model-index.json').relative_to(ROOT)), 'applied_prototypes':applied,
              'generator_sha256':sha(Path(__file__)), 'source_files_sha256':inputs,
              'display_parts':{m:len(p) for m,p in modules.items()}, 'triangles':triangles_total,
              'inline_bytes':len(fragment.encode()), 'quantization_mm':.02,
              'display_mesh_reduction':data['display_simplification'],
              'full_display_data_sha256':sha(OUT / 'display-data.json.gz'),
              'compact_display_data_sha256':sha(OUT / 'compact-display-data.json.gz'),
              'explosion_is_verified_insertion_path':False,
              'limitations':['Electronics and servo envelopes are not exact purchased-part certification.',
                             'Pi5 shown on all modules for envelope illustration, not actual assignment.',
                             'Display geometry and assembly stages do not qualify fastener stock, strength, torque or operation.']}
    assert all(sha(ROOT / p) == h for p,h in inputs.items())
    (OUT / 'view-provenance.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({'inline_bytes':len(fragment.encode()), 'triangles':triangles_total, 'overlays':applied}))


if __name__ == '__main__': main()
