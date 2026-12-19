"""Refresh Print-Preview.html from the 3MF plates: plate list, bed size and, per part, the plate mesh
and its print checks (plate contact, overhang area below 45 deg, main flat face, volume, height) plus the
area and triangles that need support from layout/support-check.json. Run after build_layouts.py and
check_supports.py.

    python hardware/print/source/build_preview.py
"""
from pathlib import Path
import base64, collections, json, re, zipfile
import numpy as np
import xml.etree.ElementTree as E

O = Path(__file__).resolve().parents[1]
NS = '{http://schemas.microsoft.com/3dmanufacturing/core/2015/02}'
MOD_KO = {'HEAD': '머리', 'CHEST': '가슴', 'ABDOMEN': '배'}
LABEL = {'lower_L': ('하판 왼쪽 (+y)', '통로 벽면이 아래'), 'lower_R': ('하판 오른쪽 (−y)', '통로 벽면이 아래'),
         'upper_base': ('상판', '지붕 아랫면이 아래 (눕혀서)'), 'gate_flap': ('게이트 판', '넓은 면이 아래'),
         'gate_hinge': ('게이트 축', '등판 아랫면이 아래'),
         'lidar_top_plate': ('라이다 상판', '원래 방향 (평판)'), 'direct_hook': ('후크', '넓은 면이 아래'),
         'motor_cap_1': ('모터 캡 L', '넓은 평면이 아래'), 'motor_cap_-1': ('모터 캡 R', '넓은 평면이 아래')}


def checks(v, f):
    t = v[f]; n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]); A = np.linalg.norm(n, axis=1) / 2
    nz = n[:, 2] / np.maximum(2 * A, 1e-12); zmin = t[:, :, 2].min(1); zmax = t[:, :, 2].max(1)
    flat = (nz < -0.999) & (zmax - zmin < 1e-4)
    planes = collections.defaultdict(float)
    for z, a in zip(np.round(zmin[flat], 3), A[flat]): planes[z] += a
    mainZ, mainA = max(planes.items(), key=lambda x: x[1])
    vol = float(np.einsum('ij,ij->i', t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() / 6)
    return dict(h=round(float(v[:, 2].max()), 1), bed=round(float(A[flat & (zmax < 1e-4)].sum())),
                over=round(float(A[(nz < -0.7071) & (zmin > 1e-4)].sum())), mainZ=round(float(mainZ), 2),
                mainA=round(float(mainA)), vol=round(vol / 1000, 1), box=[round(float(x), 1) for x in [*v.min(0), *v.max(0)]])


L = json.loads((O / 'layout/layout-checks.json').read_text())
SUP = {(r['plate'], r['part']): r for r in json.loads((O / 'layout/support-check.json').read_text())['rows']}
bed = L['plate_mm'][0]
count = collections.Counter(p['module'] for p in L['modules'])
data, mods = {}, []
for p in L['modules']:
    key = f"{p['module']}_{p['plate']}"
    mods.append([key, f"{MOD_KO[p['module']]} {p['plate']}/{count[p['module']]}"])
    root = E.fromstring(zipfile.ZipFile(O / p['file']).read('3D/3dmodel.model'))
    rows = []
    for obj in root.iter(NS + 'object'):
        mesh = obj.find(NS + 'mesh')
        v = np.array([[float(x.attrib[k]) for k in 'xyz'] for x in mesh.find(NS + 'vertices')]).astype('<f4')
        f = np.array([[int(x.attrib[k]) for k in ('v1', 'v2', 'v3')] for x in mesh.find(NS + 'triangles')]).astype('<u4')
        name = obj.attrib['name']; label, orient = LABEL[name.split('_', 1)[1]]
        sup = SUP[(Path(p['file']).name, name)]
        rows.append(dict(name=name, label=label, orient=orient, **checks(v.astype(float), f), sup=sup['support_area_mm2'],
                         s=base64.b64encode(np.array(sup['support_triangles'], '<u4').tobytes()).decode(),
                         v=base64.b64encode(v.tobytes()).decode(), i=base64.b64encode(f.tobytes()).decode()))
    data[key] = rows

page = O / 'Print-Preview.html'; t = page.read_text()
js = json.dumps(data, ensure_ascii=False, separators=(',', ':')); assert '</script' not in js
t, n1 = re.subn(r'(<script type="application/json" id="plate-data">).*?(</script>)', lambda m: m.group(1) + js + m.group(2), t, flags=re.S)
t, n2 = re.subn(r'var MODS=\[.*?\];', 'var MODS=' + json.dumps(mods, ensure_ascii=False) + ';', t)
t, n3 = re.subn(r'var LAYER=0\.2, BED=\d+;', f'var LAYER=0.2, BED={bed};', t)
assert n1 == n2 == n3 == 1
page.write_text(t)
print('preview:', len(mods), 'plates,', sum(len(r) for r in data.values()), 'parts, bed', bed)
