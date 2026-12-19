"""Pack arrival-fit candidate STLs into generic unsliced 220 mm 3MF layouts.

No scaling, mesh repair, printer settings or production-file writes. Changed
STLs marked already_oriented keep their exported bed face; unchanged STLs use
the exact recorded original layout rotation, checked against their source SHA.
"""
from pathlib import Path
from collections import defaultdict
import argparse
import hashlib
import html
import json
import math
import random
import struct
import zipfile
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont

PRINT = Path(__file__).resolve().parents[1]
CAD = PRINT.parent / 'cad'
OUT = PRINT / 'arrival-fit-candidate'
DEFAULT_MANIFEST = CAD / 'prototypes/arrival-fit-candidate/print-manifest.json'
BED, EDGE, GAP = 220.0, 5.0, 8.0
NS = 'http://schemas.microsoft.com/3dmanufacturing/core/2015/02'
ET.register_namespace('', NS)
IDENTITY = np.eye(3)
ROTATE_Z = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])


def tag(name):
    return '{' + NS + '}' + name


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_stl(path):
    b = path.read_bytes()
    assert len(b) >= 84
    n = struct.unpack_from('<I', b, 80)[0]
    assert len(b) == 84 + n * 50, 'Expected complete binary STL: ' + str(path)
    t = np.array([struct.unpack_from('<12fH', b, 84 + 50 * i)[3:12] for i in range(n)]).reshape(-1, 3, 3)
    assert len(t) and np.isfinite(t).all()
    return t


def indexed(t):
    v, ix = np.unique(t.reshape(-1, 3), axis=0, return_inverse=True)
    return v, ix.reshape(-1, 3)


def volume(t):
    return float(np.einsum('ij,ij->i', t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() / 6)


def topology(t):
    v, f = indexed(t)
    m = trimesh.Trimesh(vertices=v, faces=f, process=False)
    edges = np.sort(np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]), axis=1)
    _, counts = np.unique(edges, axis=0, return_counts=True)
    components = m.split(only_watertight=False)
    result = {'exact_vertex_merge_only': True, 'watertight': bool(m.is_watertight),
              'consistent_winding': bool(m.is_winding_consistent),
              'connected_boundary_components': len(components),
              'component_signed_volumes_mm3': [float(c.volume) for c in components],
              'boundary_edges': int(np.sum(counts == 1)), 'nonmanifold_edges': int(np.sum(counts > 2)),
              'signed_volume_mm3': volume(t), 'triangles': len(t)}
    return result


def qualify_input_mesh(name, triangles, result, entry, candidate_dir, original_row):
    """Distinguish enclosed cavity boundaries from multiple printed bodies.

    One specifically inherited original mesh has microscopic open seams; retain
    it exactly, report the defect, and do not pretend to repair or qualify it.
    """
    assert result['signed_volume_mm3'] > 0 and result['nonmanifold_edges'] == 0, (name, result)
    closed = result['watertight'] and result['consistent_winding'] and result['boundary_edges'] == 0
    if closed and result['connected_boundary_components'] == 1:
        return {'status': 'single_closed_boundary', 'mesh_defect_preserved': False}
    if closed:
        import sys
        sys.path.insert(0, str(CAD / 'source'))
        import cadlib as B
        from OCP.BRep import BRep_Builder
        from OCP.BRepTools import BRepTools
        from OCP.BRepCheck import BRepCheck_Analyzer
        from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeSolid
        from OCP.TopAbs import TopAbs_SHELL
        from OCP.TopExp import TopExp_Explorer
        from OCP.TopoDS import TopoDS_Shape, TopoDS
        path = (candidate_dir / 'changed-brep' / (name + '.brep')) if entry.get('changed', False) else CAD / 'cache' / (name + '.brep')
        shape = TopoDS_Shape()
        assert BRepTools.Read_s(shape, str(path), BRep_Builder())
        assert BRepCheck_Analyzer(shape).IsValid() and B.n_solids(shape) == 1, name
        shells = 0
        ex = TopExp_Explorer(shape, TopAbs_SHELL)
        while ex.More():
            shells += 1
            ex.Next()
        component_volumes = result['component_signed_volumes_mm3']
        assert sum(v > 0 for v in component_volumes) == 1 and all(abs(v) > 1e-8 for v in component_volumes)
        assert shells == result['connected_boundary_components'], (name, shells, result)
        relative_error = abs(result['signed_volume_mm3'] - B.volume(shape)) / abs(B.volume(shape))
        assert relative_error < .002, (name, relative_error)
        baseline_manifest = json.loads((CAD / 'print-manifest.json').read_text())
        baseline = next(q for q in baseline_manifest['files'] if q['name'] == name)
        baseline_stl = CAD / baseline['file']
        assert sha(baseline_stl) == baseline['sha256']
        baseline_topology = topology(read_stl(baseline_stl))
        old_cavities = sorted(v for v in baseline_topology['component_signed_volumes_mm3'] if v < 0)
        new_cavities = sorted(v for v in component_volumes if v < 0)
        assert len(old_cavities) == len(new_cavities) > 0, ('Not a baseline-preserved cavity', name)
        # Source and candidate tessellations use different deflections. Prove
        # preservation in BREP geometry instead of demanding identical mesh
        # cavity volumes (the baseline coarse mesh underestimates this cavity).
        baseline_brep = CAD / 'cache' / (name + '.brep')
        original_shape = TopoDS_Shape()
        assert BRepTools.Read_s(original_shape, str(baseline_brep), BRep_Builder())
        assert BRepCheck_Analyzer(original_shape).IsValid() and B.n_solids(original_shape) == 1
        def cavity_solids(body):
            cavities = []
            cursor = TopExp_Explorer(body, TopAbs_SHELL)
            while cursor.More():
                shell = TopoDS.Shell(cursor.Current())
                if B.volume(shell) < -1e-8:
                    solid = BRepBuilderAPI_MakeSolid(TopoDS.Shell(shell.Reversed())).Solid()
                    assert BRepCheck_Analyzer(solid).IsValid() and B.volume(solid) > 0
                    cavities.append(solid)
                cursor.Next()
            return sorted(cavities, key=lambda q: tuple(B.bounds(q)))
        prior, current = cavity_solids(original_shape), cavity_solids(shape)
        assert len(prior) == len(current) == len(new_cavities)
        cavity_proofs = []
        for a, b in zip(prior, current):
            intersection = B.common_volume(a, b)
            assert intersection is not None
            symmetric_difference = B.volume(a) + B.volume(b) - 2 * intersection
            assert abs(symmetric_difference) < .001, ('Candidate changed an inherited cavity', name)
            cavity_proofs.append({'brep_volume_mm3': B.volume(b), 'symmetric_difference_mm3': symmetric_difference})
        true_volumes = sorted(q['brep_volume_mm3'] for q in cavity_proofs)
        mesh_volumes = sorted(abs(v) for v in new_cavities)
        cavity_mesh_errors = [abs(a - b) / b for a, b in zip(mesh_volumes, true_volumes)]
        assert all(e < .005 for e in cavity_mesh_errors), (name, cavity_mesh_errors)
        return {'status': 'one_BREP_material_solid_with_enclosed_cavity_boundaries',
                'brep_file': str(path), 'brep_sha256': sha(path), 'brep_solids': 1, 'brep_shells': shells,
                'brep_volume_mm3': B.volume(shape), 'stl_signed_volume_relative_error': relative_error,
                'baseline_stl_file': str(baseline_stl), 'baseline_stl_sha256': baseline['sha256'],
                'baseline_brep_file': str(baseline_brep), 'baseline_brep_sha256': sha(baseline_brep),
                'cavity_preservation_brep_checks': cavity_proofs,
                'cavity_mesh_volume_relative_errors': cavity_mesh_errors,
                'cavity_mesh_volume_relative_error_limit': .005,
                'baseline_negative_shell_volumes_mm3': old_cavities,
                'candidate_negative_shell_volumes_mm3': new_cavities,
                'mesh_defect_preserved': False}
    assert name == 'HEAD_gate_flap' and not entry.get('changed', False), ('Unexpected open mesh', name, result)
    assert original_row is not None and original_row['source_stl_sha256'] == entry['sha256']
    assert result['boundary_edges'] == 8, ('Inherited seam pattern changed', name, result)
    rounded = topology(np.round(triangles, 5))
    assert rounded['watertight'] and rounded['consistent_winding'] and rounded['connected_boundary_components'] == 1
    assert rounded['boundary_edges'] == rounded['nonmanifold_edges'] == 0
    return {'status': 'inherited_HEAD_gate_flap_microseams_preserved', 'mesh_defect_preserved': True,
            'original_stl_sha256_verified': True, 'raw_boundary_edges': result['boundary_edges'],
            'diagnostic_only_rounded_1e_minus5_mm_topology': rounded,
            'note': 'Rounding was diagnostic only. Exported 3MF retains every original triangle coordinate under a rigid transform; no repair and no manufacturing qualification.'}


def pack_order(rectangles):
    free = [(EDGE, EDGE, BED - 2 * EDGE + GAP, BED - 2 * EDGE + GAP)]
    placed = []
    for name, width, height in rectangles:
        choices = []
        for x, y, fw, fh in free:
            for rotate, (w, h) in enumerate([(width + GAP, height + GAP), (height + GAP, width + GAP)]):
                if w <= fw + 1e-7 and h <= fh + 1e-7:
                    choices.append(((min(fw - w, fh - h), max(fw - w, fh - h)), x, y, w, h, rotate))
        if not choices:
            return None
        _, px, py, pw, ph, rotate = min(choices)
        placed.append({'name': name, 'xy_mm': [px, py], 'rotate_z_90': bool(rotate)})
        split = []
        for x, y, w, h in free:
            if px >= x + w or px + pw <= x or py >= y + h or py + ph <= y:
                split.append((x, y, w, h))
                continue
            if px > x:
                split.append((x, y, px - x, h))
            if px + pw < x + w:
                split.append((px + pw, y, x + w - px - pw, h))
            if py > y:
                split.append((x, y, w, py - y))
            if py + ph < y + h:
                split.append((x, py + ph, w, y + h - py - ph))
        free = []
        for i, a in enumerate(split):
            if min(a[2:]) <= 1e-7:
                continue
            if any(i != j and a[0] >= b[0] - 1e-7 and a[1] >= b[1] - 1e-7
                   and a[0] + a[2] <= b[0] + b[2] + 1e-7 and a[1] + a[3] <= b[1] + b[3] + 1e-7
                   and (a != b or j < i) for j, b in enumerate(split)):
                continue
            free.append(a)
    return placed


def fit(rectangles):
    rng = random.Random(20261106)
    orders = [sorted(rectangles, key=lambda q: q[1] * q[2], reverse=True),
              sorted(rectangles, key=lambda q: max(q[1:]), reverse=True)]
    for _ in range(120):
        r = list(rectangles)
        rng.shuffle(r)
        orders.append(r)
    for order in orders:
        result = pack_order(order)
        if result is not None:
            return result
    return None


def group_plates(rectangles):
    groups = []
    for rect in sorted(rectangles, key=lambda q: q[1] * q[2], reverse=True):
        assert fit([rect]) is not None, ('Part exceeds generic bed allowance without scaling', rect)
        for group in groups:
            if fit(group + [rect]) is not None:
                group.append(rect)
                break
        else:
            groups.append([rect])
    return [fit(group) for group in groups]


def make_preview(path, module, plate_number, count, rows, meshes):
    fontfile = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
    font = ImageFont.truetype(fontfile, 17)
    titlefont = ImageFont.truetype(fontfile, 22)
    image = Image.new('RGB', (1100, 1100 + 29 * len(rows)), 'white')
    draw = ImageDraw.Draw(image)
    scale, left, top = 4.1, 60, 65
    def xy(v):
        return left + float(v[0]) * scale, top + (BED - float(v[1])) * scale
    draw.text((60, 18), f'{module} {plate_number}/{count} | 220 x 220 mm | 1:1 | UNSLICED CANDIDATE', fill='#172c3c', font=titlefont)
    draw.rectangle([xy((0, BED)), xy((BED, 0))], outline='#172c3c', width=3)
    for g in range(20, 220, 20):
        draw.line([xy((g, 0)), xy((g, BED))], fill='#e9edf0')
        draw.line([xy((0, g)), xy((BED, g))], fill='#e9edf0')
    colors = ['#82b8d8', '#e1b777', '#82c4ad', '#b59dce', '#d2cc88', '#9daed6', '#dda899']
    for i, row in enumerate(rows):
        for tri in meshes[row['name']]:
            draw.polygon([xy(v) for v in tri], fill=colors[i % len(colors)])
        lo, hi = row['bounds_mm']
        draw.rectangle([xy((lo[0], hi[1])), xy((hi[0], lo[1]))], outline='#39444d')
        draw.text(xy((lo[0] + 1, hi[1] - 1)), str(i + 1), fill='#101010', font=font)
        draw.text((60, 1005 + 29 * i), f'{i + 1}. {row["name"]}', fill='#172c3c', font=font)
    draw.text((60, image.height - 42), '8 mm part gap / 5 mm edge margin. No supports, brim or printer profile.', fill='#704717', font=font)
    image.save(path)


def write_plate(module, number, count, placements, sources):
    model = ET.Element(tag('model'), {'unit': 'millimeter', '{http://www.w3.org/XML/1998/namespace}lang': 'en-US'})
    ET.SubElement(model, tag('metadata'), {'name': 'Title'}).text = f'MASCOT arrival-fit candidate {module} {number}/{count}'
    ET.SubElement(model, tag('metadata'), {'name': 'Description'}).text = '1:1 generic unsliced engineering layout. No printer profile, supports, brim, toolpath or manufacturing release.'
    resources, build = ET.SubElement(model, tag('resources')), ET.SubElement(model, tag('build'))
    expected, rows = {}, []
    for object_id, placement in enumerate(placements, 1):
        name = placement['name']
        source = sources[name]
        rotation = (ROTATE_Z @ source['rotation']) if placement['rotate_z_90'] else source['rotation']
        assert np.allclose(rotation @ rotation.T, IDENTITY, atol=1e-10) and abs(np.linalg.det(rotation) - 1) < 1e-10
        triangles = source['triangles'] @ rotation.T
        translation = np.array([*placement['xy_mm'], 0.]) - triangles.min(axis=(0, 1))
        triangles += translation
        vertices, faces = indexed(triangles)
        obj = ET.SubElement(resources, tag('object'), {'id': str(object_id), 'type': 'model', 'name': name})
        mesh = ET.SubElement(obj, tag('mesh'))
        vv, ff = ET.SubElement(mesh, tag('vertices')), ET.SubElement(mesh, tag('triangles'))
        for v in vertices:
            ET.SubElement(vv, tag('vertex'), dict(zip('xyz', (format(x, '.17g') for x in v))))
        for f in faces:
            ET.SubElement(ff, tag('triangle'), dict(zip(['v1', 'v2', 'v3'], map(str, f))))
        ET.SubElement(build, tag('item'), {'objectid': str(object_id)})
        expected[name] = triangles
        rows.append({'name': name, 'source_stl': str(source['path']), 'source_stl_sha256': source['sha256'],
                     'already_oriented': source['already_oriented'], 'base_orientation_policy': source['orientation'],
                     'source_mesh_repaired': source['mesh_repaired'], 'source_geometry_changed': source['geometry_changed'],
                     'base_rotation_matrix': source['rotation'].tolist(), 'rotation_matrix': rotation.tolist(),
                     'translation_mm': translation.tolist(), 'scale': 1,
                     'bounds_mm': [triangles.min(axis=(0, 1)).tolist(), triangles.max(axis=(0, 1)).tolist()]})
    dest = OUT / f'MASCOT_ARRIVAL_{module}_{number}_220mm.3mf'
    with zipfile.ZipFile(dest, 'w', zipfile.ZIP_DEFLATED) as z:
        z.writestr('[Content_Types].xml', '<?xml version="1.0"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
        z.writestr('_rels/.rels', '<?xml version="1.0"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
        z.writestr('3D/3dmodel.model', ET.tostring(model, encoding='utf-8', xml_declaration=True))
    with zipfile.ZipFile(dest) as z:
        assert z.testzip() is None
        root = ET.fromstring(z.read('3D/3dmodel.model'))
    assert root.attrib['unit'] == 'millimeter'
    objects = root.find(tag('resources')).findall(tag('object'))
    items = root.find(tag('build')).findall(tag('item'))
    assert len(objects) == len(items) == len(placements)
    assert {q.attrib['id'] for q in objects} == {q.attrib['objectid'] for q in items}
    assert {q.attrib['name'] for q in objects} == set(expected)
    for obj in objects:
        name = obj.attrib['name']
        mesh = obj.find(tag('mesh'))
        vertices = np.array([[float(v.attrib[k]) for k in 'xyz'] for v in mesh.find(tag('vertices'))])
        faces = np.array([[int(f.attrib[k]) for k in ['v1', 'v2', 'v3']] for f in mesh.find(tag('triangles'))])
        assert faces.min() >= 0 and faces.max() < len(vertices)
        got = vertices[faces]
        assert np.array_equal(got, expected[name]), '3MF altered triangle coordinates'
        assert math.isclose(volume(got), volume(sources[name]['triangles']), rel_tol=1e-8, abs_tol=1e-5)
        check = topology(got)
        before = sources[name]['input_topology']
        for key in ['watertight', 'consistent_winding', 'connected_boundary_components', 'boundary_edges', 'nonmanifold_edges', 'triangles']:
            assert check[key] == before[key], ('Topology changed during layout', name, key)
        row = next(q for q in rows if q['name'] == name)
        row.update(readback_exact=True, topology=check, input_mesh_status=sources[name]['mesh_status'])
        lo, hi = got.min(axis=(0, 1)), got.max(axis=(0, 1))
        assert abs(lo[2]) < 1e-7 and min(lo[:2]) >= EDGE - 1e-6 and max(hi[:2]) <= BED - EDGE + 1e-6
    for i, first in enumerate(rows):
        for second in rows[i + 1:]:
            a, b = first['bounds_mm'], second['bounds_mm']
            separation = max(*(b[0][k] - a[1][k] for k in (0, 1)), *(a[0][k] - b[1][k] for k in (0, 1)))
            assert separation >= GAP - 1e-6, (first['name'], second['name'], separation)
    preview = OUT / f'{module}-{number}-layout.png'
    make_preview(preview, module, number, count, rows, expected)
    return {'module': module, 'plate': number, 'file': dest.name, 'sha256': sha(dest),
            'preview': preview.name, 'parts': len(rows), 'passed': True, 'rows': rows}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--manifest', type=Path, default=DEFAULT_MANIFEST)
    args = parser.parse_args()
    manifest_path = args.manifest.resolve()
    generator_sha = sha(Path(__file__))
    manifest_sha = sha(manifest_path)
    candidate = json.loads(manifest_path.read_text())
    original_layout_path = PRINT / 'layout/layout-checks.json'
    original_layout_sha = sha(original_layout_path)
    original_layout = json.loads(original_layout_path.read_text())
    original_rows = {r['name']: r for module in original_layout['modules'] for r in module['rows']}
    sources = {}
    assert len({q['name'] for q in candidate['files']}) == len(candidate['files'])
    for entry in candidate['files']:
        name = entry['name']
        assert entry['module'] in ['HEAD', 'CHEST', 'ABDOMEN']
        path = (manifest_path.parent / entry['file']).resolve()
        assert sha(path) == entry['sha256'], name
        triangles = read_stl(path)
        input_topology = topology(triangles)
        already = entry.get('already_oriented', False)
        assert isinstance(already, bool)
        mesh_status = qualify_input_mesh(name, triangles, input_topology, entry, manifest_path.parent, original_rows.get(name))
        if already:
            rotation, orientation = IDENTITY.copy(), 'Candidate STL already oriented; preserve its exported bed face.'
        else:
            row = original_rows[name]
            assert row['source_stl_sha256'] == entry['sha256'], ('Unchanged STL differs from original orientation record', name)
            rotation = np.array(row['rotation_matrix'], dtype=float)
            orientation = 'Original verified layout rotation: ' + row['orientation']
        assert np.allclose(rotation @ rotation.T, IDENTITY, atol=1e-10) and abs(np.linalg.det(rotation) - 1) < 1e-10
        oriented = triangles @ rotation.T
        sources[name] = {'path': path, 'sha256': entry['sha256'], 'module': entry['module'],
                         'triangles': triangles, 'rotation': rotation, 'orientation': orientation,
                         'already_oriented': already, 'input_topology': input_topology, 'mesh_status': mesh_status,
                         'mesh_repaired': entry.get('mesh_repaired', False), 'geometry_changed': entry.get('geometry_changed', entry.get('changed', False)),
                         'size_mm': (oriented.max(axis=(0, 1)) - oriented.min(axis=(0, 1))).tolist()}
    report = {'source_manifest': str(manifest_path), 'source_manifest_sha256': manifest_sha,
              'source_manifest_metadata': {k: v for k, v in candidate.items() if k != 'files'},
              'source_candidate_step_sha256': candidate.get('source_step_sha256', candidate.get('candidate_step_sha256')),
              'generator_sha256': generator_sha, 'original_layout_sha256': original_layout_sha,
              'plate_mm': [BED, BED], 'scale': 1, 'minimum_part_gap_mm': GAP, 'minimum_edge_margin_mm': EDGE,
              'sliced': False, 'manufacturing_release': False, 'printer_profile': None,
              'supports_generated': False, 'brim_generated': False, 'print_orientation_qualified': False,
              'maximum_model_height_mm': max(q['size_mm'][2] for q in sources.values()),
              'input_mesh_exceptions': {n: q['mesh_status'] for n, q in sources.items() if q['mesh_status']['status'] != 'single_closed_boundary'},
              'packing_optimality_claim': False, 'modules': []}
    OUT.mkdir(parents=True, exist_ok=True)
    for module in ['HEAD', 'CHEST', 'ABDOMEN']:
        rectangles = [(name, *q['size_mm'][:2]) for name, q in sources.items() if q['module'] == module]
        plates = group_plates(rectangles)
        for number, placements in enumerate(plates, 1):
            row = write_plate(module, number, len(plates), placements, sources)
            report['modules'].append(row)
            print(row['file'], row['parts'], 'parts; readback passed', flush=True)
    emitted = [q['name'] for plate in report['modules'] for q in plate['rows']]
    assert len(emitted) == len(set(emitted)) == len(sources) and set(emitted) == set(sources)
    report['total_parts'] = len(sources)
    report['total_plates'] = len(report['modules'])
    (OUT / 'layout-checks.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    cards = ''.join(f'<article><h2>{html.escape(q["module"])} — {q["plate"]}</h2><a href="{q["file"]}">3MF 다운로드</a><img src="{q["preview"]}" alt="{q["module"]} plate {q["plate"]}"></article>' for q in report['modules'])
    page = '<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>MASCOT arrival-fit candidate</title><style>body{font:16px sans-serif;color:#20313d;max-width:1300px;margin:30px auto;padding:0 20px}main{display:grid;grid-template-columns:repeat(auto-fit,minmax(400px,1fr));gap:24px}article{border:1px solid #ccd5db;padding:16px}img{display:block;width:100%}h1{font-size:26px}</style><h1>MASCOT 도착 부품 반영 후보 배치</h1><p>220 × 220 mm, 배율 100%, 부품 간격 8 mm, 가장자리 5 mm. 일반 3MF 배치이며 슬라이싱·서포트·브림·프린터 프로파일이 없습니다. 최종 출력 승인본이 아닙니다.</p><main>' + cards + '</main></html>'
    (OUT / 'Print-Preview.html').write_text(page)
    preserved_defects = [n for n, q in sources.items() if q['mesh_status']['mesh_defect_preserved']]
    repair_sources = [n for n, q in sources.items() if q['mesh_repaired']]
    mesh_note = ('입력에 남은 메시 결함: ' + ', '.join(preserved_defects) + '. 원본을 그대로 보존했으며 수리 또는 닫힌 메시 합격으로 표시하지 않습니다. ') if preserved_defects else '입력 메시 중 열린 경계를 그대로 보존한 예외는 없습니다. '
    if repair_sources:
        mesh_note += '후보 CAD 단계에서 메시 수리된 입력: ' + ', '.join(repair_sources) + '. 이 배치 생성기는 해당 입력을 추가로 수정하지 않았습니다. '
    (OUT / 'README.md').write_text('# 도착 부품 반영 후보 출력 배치\n\n[배치 미리보기](Print-Preview.html)에서 각 플레이트와 3MF를 확인할 수 있습니다.\n\n'
        + f'부품 {len(sources)}개를 {len(report["modules"])}개 플레이트에 배치했습니다. 220×220 mm, 배율100%, 가장자리5 mm, 부품 사이8 mm입니다. 변경 STL은 지정된 출력 자세를 유지하고, 변경 없는 STL은 기존 배치의 원본 해시와 회전행렬을 확인해 같은 베드 접촉면을 유지했습니다.\n\n'
        + '모든 3MF를 ZIP/XML로 다시 읽어 형상 좌표·부품 수·체적·입력 메시 상태 유지·베드 범위·간격을 확인했습니다. 내부 공동을 가진 단일 BREP 솔리드의 여러 경계 셸을 별도 출력 부품으로 세지 않습니다. ' + mesh_note + '[검증 기록](layout-checks.json)의 input_mesh_exceptions에 근거가 있습니다.\n\n'
        + '**일반 미슬라이싱 3MF입니다.** 실제 프린터의 금지영역·노즐·재료·출력 높이·서포트·브림·슬라이서 설정은 포함되지 않으며 제조 승인 상태는 false입니다. 프린터로 작업을 전송하지 않았습니다.\n')
    hashes = {'manufacturing_release': False, 'files': [{'file': p.name, 'sha256': sha(p)}
              for p in sorted(OUT.iterdir()) if p.is_file() and p.name != 'manifest.json']}
    (OUT / 'manifest.json').write_text(json.dumps(hashes, indent=2) + '\n')
    assert sha(Path(__file__)) == generator_sha and sha(manifest_path) == manifest_sha and sha(original_layout_path) == original_layout_sha
    assert all(sha(q['path']) == q['sha256'] for q in sources.values())
    assert all(sha(Path(q['mesh_status']['brep_file'])) == q['mesh_status']['brep_sha256'] for q in sources.values() if 'brep_file' in q['mesh_status'])
    assert all(sha(Path(q['mesh_status']['baseline_brep_file'])) == q['mesh_status']['baseline_brep_sha256'] for q in sources.values() if 'baseline_brep_file' in q['mesh_status'])
    print(json.dumps({'parts': len(sources), 'plates': len(report['modules']), 'output': str(OUT), 'manufacturing_release': False}))


if __name__ == '__main__':
    main()
