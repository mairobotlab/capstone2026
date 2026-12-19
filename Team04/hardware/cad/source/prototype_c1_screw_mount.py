"""Isolated R36J C1 screw-mount experiment; never updates production CAD/cache.

Run from any directory with: conda run -n mascot python <this file>
The official C1 mounting drawing is the thread specification. OEM STEP cylinders
are only geometric references. Every numerical tolerance below is UNQUALIFIED.
"""
from pathlib import Path
import hashlib
import json
import math
import struct

import cadlib as B
from support_free import read, unify
from step_io import read_parts
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
from OCP.gp import gp_Vec
from OCP.StlAPI import StlAPI_Writer
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
import trimesh

CAD = Path(__file__).resolve().parents[1]
OUT = CAD / 'prototypes/c1-screw-mount'
RESEARCH = CAD.parent / 'parts/research/20261106/c1'
SOURCE_STEP_SHA = 'a981a0133f095adbbbda7b63b49c813b758cbc05c84323756cb8e1839a5234f7'
INDEX_SHA = '0a4fa541e46027846d09c2a4c90ccb7bc0a37d77fa84ddc7f54ba20f41d7dcb2'
CACHE_SHA = {
    'HEAD_lidar_top_plate': '3f8a282ea5e1f621acd6cf2221736adff9501ef5dad27e38a057bab69f9ff66b',
    'HEAD_C1_BODY_OEM': 'fde72ed7f25c4b352f57908f7c85189f0f3458a1965cc3a4ec763c3dbf258473',
    'HEAD_upper_base': '142b4b25646c9fe0d56b9c64e738feca9a008f55ed996e8aed7f1e16a2e206a3',
    'CHEST_lidar_top_plate': '544d03a1927369cfdcc9283b1e87d1ae67e5c2c1e89658ed226c0607243f0e6a',
    'CHEST_C1_BODY_OEM': '2f99cfdd2b149ad0b025b9eca9dbb0cbaf6752cad73dd9b61175304c90215673',
    'CHEST_upper_base': '3996539fc12c6a3da95d824cecc6d2ebaf5666e20368ed2f968476565fa6b6df',
    'ABDOMEN_lidar_top_plate': '3d6641bdbe6472fbb0036f499a917d61070c5971d5e69392eefc3824762b8fa1',
    'ABDOMEN_C1_BODY_OEM': '072bddc9ee0017c22274177a56002ded8bb7a24eb0044df8c10a8eb41b9cd0bf',
    'ABDOMEN_upper_base': '8fa5cec2535bb03b405af9dc4031c44d436b2f8671d876c3228a524ad715b106',
}
MODULES = {'HEAD': 0.0, 'CHEST': 150.0, 'ABDOMEN': 300.0}
THETA = math.atan(0.5 / 35)
ANGLE = math.degrees(THETA)
PIVOT = (86.0, 0.0, 75.0)
HOLES = [(64.5, -21.5), (64.5, 21.5), (107.5, -21.5), (107.5, 21.5)]
ROOF_HOLES = [(55.0, -8.0), (55.0, 8.0), (117.0, -8.0), (117.0, 8.0)]
PAD_D = 8.0  # annular material-verification region, not an isolated pad
ROOF_POCKET_D = 6.4  # trial clearance around the existing nominal 5.8 mm roof bosses
BORE_D = 2.9
SEAT_OFFSET = 3.0
SCREW_LENGTH = 6.0
SHANK_D = 2.5
HEAD_D = 5.0  # deliberate clearance-design envelope, not an identified purchase SKU
HEAD_H = 2.5  # deliberate clearance-design envelope, not an identified purchase SKU
TOOL_D = 6.0
TOOL_LENGTH = 30.0
EPS_VOLUME = 1e-3


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def tilted(s):
    return B.rot(s, PIVOT, (0, 1, 0), ANGLE)


def point(x, y, z):
    return [86 + (x - 86) * math.cos(THETA) + (z - 75) * math.sin(THETA),
            y, 75 - (x - 86) * math.sin(THETA) + (z - 75) * math.cos(THETA)]


def overlap_bounds(a, b, margin=0):
    return all(min(a[i + 3], b[i + 3]) - max(a[i], b[i]) > -margin for i in range(3))


def common_volume(a, b):
    v = B.common_volume(a, b)
    if v is None:
        raise RuntimeError('failed intersection')
    return max(0.0, v)


def distance(a, b):
    d = BRepExtrema_DistShapeShape(a, b)
    d.Perform()
    assert d.IsDone()
    return d.Value()


def cylinders(shape):
    out = []
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        face = TopoDS.Face(ex.Current())
        a = BRepAdaptor_Surface(face)
        if a.GetType() == GeomAbs_Cylinder:
            c = a.Cylinder()
            if abs(c.Axis().Direction().Z()) > 0.999:
                p = c.Location()
                out.append({'radius_mm': c.Radius(), 'origin_mm': [p.X(), p.Y(), p.Z()],
                            'bounds_mm': B.bounds(face)})
        ex.Next()
    return out


def nominal_geometry(original):
    # Fill downward using the original XY outline, including its open cable slot.
    # Trim to one plane 3 mm below the C1 base, normal to its actual thread axes.
    # Unlike four isolated pads, the broad lower face can lie directly on the bed.
    # Original rear thickness is about 1.5 mm: a single -2 mm copy would leave
    # an internal gap. Overlapping 0.75 mm steps fill the full vertical interval.
    plate = B.fuse(original, *(B.move(original, dz=z) for z in (-0.75, -1.5, -2.25)))
    above_lower_plane = tilted(B.box(-100, 300, -150, 150, 75 - SEAT_OFFSET, 200))
    plate = B.common(plate, above_lower_plane)
    for x, y in ROOF_HOLES:
        # Roof bosses still stop at original z73; their axes remain global Z.
        plate = B.cut(plate, B.cylz(x, y, 68, ROOF_POCKET_D / 2, 5))
    pads, bores, shanks, heads, tools = {}, {}, {}, {}, {}
    for i, (x, y) in enumerate(HOLES, 1):
        # Every pad top is the unchanged sensor base plane. Every bearing face is
        # 3 mm below that plane, along the same normal as the C1 threaded holes.
        pads[str(i)] = tilted(B.cylz(x, y, 75 - SEAT_OFFSET, PAD_D / 2, SEAT_OFFSET))
        bores[str(i)] = tilted(B.cylz(x, y, 75 - SEAT_OFFSET - 1, BORE_D / 2, SEAT_OFFSET + 2))
        shanks[str(i)] = tilted(B.cylz(x, y, 75 - SEAT_OFFSET, SHANK_D / 2, SCREW_LENGTH))
        heads[str(i)] = tilted(B.cylz(x, y, 75 - SEAT_OFFSET - HEAD_H, HEAD_D / 2, HEAD_H))
        tools[str(i)] = tilted(B.cylz(x, y, 75 - SEAT_OFFSET - HEAD_H - TOOL_LENGTH,
                                    TOOL_D / 2, TOOL_LENGTH))
    for bore in bores.values():
        plate = B.cut(plate, bore)
    return unify(plate), pads, bores, shanks, heads, tools


def independent_continuous_plate(original, bores):
    """Independent continuity oracle: true extrusion of complete original bottom faces.

    This catches a hidden horizontal void even if a faulty shifted-copy build is
    still one connected solid through its thicker front edge.
    """
    result = original
    count = 0
    ex = TopExp_Explorer(original, TopAbs_FACE)
    while ex.More():
        face = TopoDS.Face(ex.Current())
        adaptor = BRepAdaptor_Surface(face)
        bb = B.bounds(face)
        if adaptor.GetType() == GeomAbs_Plane and abs(bb[2] - 73) < 1e-6 and abs(bb[5] - 73) < 1e-6:
            result = B.fuse(result, BRepPrimAPI_MakePrism(face, gp_Vec(0, 0, -2.25)).Shape())
            count += 1
        ex.Next()
    assert count > 0
    result = B.common(result, tilted(B.box(-100, 300, -150, 150, 72, 200)))
    for x, y in ROOF_HOLES:
        result = B.cut(result, B.cylz(x, y, 68, ROOF_POCKET_D / 2, 5))
    for bore in bores.values():
        result = B.cut(result, bore)
    return unify(result), count


def write_stl(shape, path):
    BRepMesh_IncrementalMesh(shape, 0.03, False, 0.15, True)
    w = StlAPI_Writer()
    w.ASCIIMode = False
    assert w.Write(shape, str(path))
    # Match the repository exporter: omit only repeated-vertex triangles.
    raw = path.read_bytes()
    count = struct.unpack_from('<I', raw, 80)[0]
    keep = []
    for i in range(count):
        row = raw[84 + 50 * i:134 + 50 * i]
        verts = [tuple(round(x, 5) for x in struct.unpack_from('<3f', row, 12 + 12 * k)) for k in range(3)]
        if len(set(verts)) == 3:
            keep.append(row)
    path.write_bytes(raw[:80] + struct.pack('<I', len(keep)) + b''.join(keep))
    mesh = trimesh.load_mesh(path, process=True)
    report = {'watertight': bool(mesh.is_watertight), 'winding_consistent': bool(mesh.is_winding_consistent),
              'connected_components': len(mesh.split(only_watertight=False)), 'triangles': len(mesh.faces),
              'degenerate_repeated_vertex_triangles_removed': count - len(keep),
              'bounds_mm': mesh.bounds.tolist(), 'volume_mm3': float(mesh.volume),
              'brep_volume_mm3': B.volume(shape),
              'relative_volume_error': abs(mesh.volume - B.volume(shape)) / B.volume(shape)}
    assert report['watertight'] and report['winding_consistent'] and report['connected_components'] == 1
    assert report['relative_volume_error'] < 0.002
    return report


def main():
    generator_sha = sha(Path(__file__))
    assert sha(CAD / 'model-index.json') == INDEX_SHA, 'Source index changed; review before regenerating.'
    m = json.loads((CAD / 'model-index.json').read_text())
    assert m['revision'] == 'R36J' and m['source_step_sha256'] == SOURCE_STEP_SHA
    assert sha(CAD / 'MASCOT.step') == SOURCE_STEP_SHA
    for name, digest in CACHE_SHA.items():
        assert sha(CAD / 'cache' / (name + '.brep')) == digest, name
    OUT.mkdir(parents=True, exist_ok=True)
    source_hashes = {}
    source_metadata_checks = {}
    loaded = {}

    def load(name):
        if name not in loaded:
            p = CAD / 'cache' / (name + '.brep')
            source_hashes[name] = sha(p)
            s = read(name)
            assert BRepCheck_Analyzer(s).IsValid()
            delta = abs(B.volume(s) - m['parts'][name]['volume_mm3'])
            tolerance = max(0.001, 1e-6 * abs(m['parts'][name]['volume_mm3']))
            # BREP round-trip integration changes the OEM aggregate by 0.013 mm3
            # (about 4e-7 relative). Exact cache SHA guards identity; this checks
            # metadata consistency within a declared numerical, not print, tolerance.
            assert delta < tolerance, (name, delta, tolerance)
            assert max(abs(a - b) for a, b in zip(B.bounds(s), m['parts'][name]['bounds_mm'])) < 0.001, name
            source_metadata_checks[name] = {'volume_delta_mm3': delta, 'numerical_volume_tolerance_mm3': tolerance}
            loaded[name] = s
        return loaded[name]

    original = load('HEAD_lidar_top_plate')
    plate, pads, bores, shanks, heads, tools = nominal_geometry(original)
    assert BRepCheck_Analyzer(plate).IsValid() and B.n_solids(plate) == 1
    continuous, bottom_face_count = independent_continuous_plate(original, bores)
    continuous_difference = B.volume(plate) + B.volume(continuous) - 2 * common_volume(plate, continuous)
    assert abs(continuous_difference) < EPS_VOLUME
    inputs = {
        'status': 'ISOLATED_PROTOTYPE_NOT_MANUFACTURING_RELEASE',
        'source_revision': m['revision'], 'source_step_sha256': SOURCE_STEP_SHA,
        'source_index_sha256': INDEX_SHA, 'generator_sha256': generator_sha,
        'official_sources': json.loads((RESEARCH / 'sources.json').read_text())['files'],
        'official_specification': {'thread': '4 x M2.5', 'hole_pitch_mm': [43, 43],
                                   'maximum_sensor_penetration_mm': 4, 'drawing_general_tolerance_mm': 0.2,
                                   'minimum_engagement_mm': None, 'tightening_torque_Nm': None},
        'preserved': {'sensor_base_pivot_mm': PIVOT, 'tilt_deg_exact': ANGLE,
                      'existing_index_rounded_tilt_deg': m['lidar_tilt_deg'],
                      'existing_index_rounded_scan_datum_mm': m['lidar_datum'],
                      'roof_attachment_holes_module_local_mm': ROOF_HOLES,
                      'roof_attachment_hole_axis': 'global +Z'},
        'design': {'normal': [math.sin(THETA), 0, math.cos(THETA)],
                   'sensor_holes_before_tilt_mm': [[x, y, 75] for x, y in HOLES],
                   'sensor_holes_after_tilt_mm': [point(x, y, 75) for x, y in HOLES],
                   'bearing_centres_after_tilt_mm': [point(x, y, 72) for x, y in HOLES],
                   'underside': 'Continuous plane 3 mm below C1 base along normal; original XY outline and cable slot preserved.',
                   'annular_material_check_outer_diameter_mm': PAD_D, 'trial_clearance_hole_mm': BORE_D,
                   'normal_plate_thickness_at_sensor_holes_mm': SEAT_OFFSET, 'verified_annular_radial_wall_mm': (PAD_D - BORE_D) / 2,
                   'roof_boss_trial_pocket_diameter_mm': ROOF_POCKET_D, 'roof_boss_pocket_ceiling_z_mm': 73,
                   'nominal_roof_boss_outer_diameter_mm': 5.8, 'nominal_roof_pocket_radial_clearance_mm': 0.3,
                   'roof_boss_pocket_axis': 'global +Z',
                   'candidate_screw': 'M2.5 x 6, NOT confirmed in stock', 'screw_length_under_head_mm': SCREW_LENGTH,
                   'nominal_sensor_penetration_mm': SCREW_LENGTH - SEAT_OFFSET,
                   'candidate_head_design_envelope_mm': {'diameter': HEAD_D, 'height': HEAD_H},
                   'tool_design_envelope_mm': {'diameter': TOOL_D, 'shaft_length': TOOL_LENGTH},
                   'head_and_tool_are_purchased_product_specs': False},
        'tolerances': {'qualification': False, 'print_position_mm': None, 'printed_hole_diameter_mm': None,
                       'bearing_to_base_thickness_mm': None, 'screw_length_tolerance_mm': None,
                       'maximum_penetration_condition': 'L_max - t_min <= 4 mm; t measured along actual sensor normal',
                       'nominal_penetration_margin_mm': 1,
                       'clearance_note': '2.9 minus 2.5 gives nominal radial clearance 0.2 mm only; does not absorb an unbounded print error or establish worst-case hole-pattern fit.',
                       'roof_pocket_note': '6.4 minus 5.8 gives nominal radial clearance 0.3 mm only; actual roof-boss and printed pocket errors are unverified.',
                       'minimum_engagement_and_torque': 'Not specified in inspected manufacturer documents; not qualified here.'},
        'physical_test_pass': False, 'manufacturing_release': False,
    }
    report = {'status': 'nominal_geometry_only', 'prototype_valid_brep': True, 'prototype_solids': 1,
              'volume_mm3': B.volume(plate), 'bounds_in_HEAD_assembly_mm': B.bounds(plate),
              'plate_geometry_equivalence': {}, 'pad_full_ring_checks': [], 'roof_hole_preservation': [],
              'oem_mount_datum_matches': {}, 'module_context_checks': {}, 'tool_access': {},
              'whole_plate_continuity': {'method': 'Compare overlapping-copy result to true downward extrusion of original bottom faces, with identical trim and bores.',
                                         'original_bottom_faces': bottom_face_count,
                                         'symmetric_difference_mm3': continuous_difference},
              'physical_test_pass': False, 'tolerance_qualified': False, 'manufacturing_release': False}
    # Check that each complete annular pad is retained, including the 2.55 mm wall.
    for i in pads:
        ring = B.cut(pads[i], bores[i])
        missing = B.volume(ring) - common_volume(ring, plate)
        assert abs(missing) < EPS_VOLUME
        report['pad_full_ring_checks'].append({'hole': i, 'missing_ring_volume_mm3': missing,
                                               'nominal_radial_wall_mm': (PAD_D - BORE_D) / 2})
    for x, y in ROOF_HOLES:
        zone = B.cylz(x, y, 73, 3.1, 7)
        a, b = B.common(original, zone), B.common(plate, zone)
        delta = B.volume(a) + B.volume(b) - 2 * common_volume(a, b)
        assert abs(delta) < EPS_VOLUME
        report['roof_hole_preservation'].append({'xy_mm': [x, y], 'zone_radius_mm': 3.1, 'zone_z_mm': [73, 80],
                                                  'symmetric_difference_mm3': delta})

    for mod, offset in MODULES.items():
        prior = load(mod + '_lidar_top_plate')
        local = B.move(prior, dx=-offset)
        mismatch = B.volume(original) + B.volume(local) - 2 * common_volume(original, local)
        assert abs(mismatch) < EPS_VOLUME, (mod, mismatch)
        report['plate_geometry_equivalence'][mod] = {'x_offset_mm': offset, 'symmetric_difference_mm3': mismatch}
        sensor = load(mod + '_C1_BODY_OEM')
        untilted = B.rot(B.move(sensor, dx=-offset), PIVOT, (0, 1, 0), -ANGLE)
        surfaces = cylinders(untilted)
        matches = []
        for x, y in HOLES:
            found = [r for r in surfaces if abs(r['origin_mm'][0] - x) < 1e-5
                     and abs(r['origin_mm'][1] - y) < 1e-5 and abs(r['bounds_mm'][2] - 75) < 1e-4]
            assert found, (mod, x, y)
            matches.append({'hole_before_tilt_mm': [x, y, 75], 'surfaces': found,
                            'meaning': 'OEM surface axis agreement only; not thread verification'})
        report['oem_mount_datum_matches'][mod] = matches
        subjects = {'prototype_plate': B.move(plate, dx=offset)}
        subjects.update({f'candidate_shank_{i}': B.move(s, dx=offset) for i, s in shanks.items()})
        subjects.update({f'candidate_head_{i}': B.move(s, dx=offset) for i, s in heads.items()})
        local_parts = {n: q for n, q in m['parts'].items() if q['module'] == mod and n != mod + '_lidar_top_plate'}
        checks = {}
        for label, shape in subjects.items():
            bb = B.bounds(shape)
            row = {'intersection_checks': [], 'broadphase_separated': [], 'overlaps': [], 'nearby_head_clearances': []}
            for name, q in local_parts.items():
                if overlap_bounds(bb, q['bounds_mm']):
                    v = common_volume(shape, load(name))
                    entry = {'part': name, 'kind': q['kind'], 'intersection_mm3': v}
                    row['intersection_checks'].append(entry)
                    if v > EPS_VOLUME:
                        row['overlaps'].append(entry)
                else:
                    row['broadphase_separated'].append(name)
                if label.startswith('candidate_head') and overlap_bounds(bb, q['bounds_mm'], margin=5):
                    row['nearby_head_clearances'].append({'part': name, 'kind': q['kind'],
                                                         'distance_mm': distance(shape, load(name))})
            assert not row['overlaps'], (mod, label, row['overlaps'])
            # The original plate was excluded because it is replaced, so check new plate explicitly.
            if label != 'prototype_plate':
                v = common_volume(shape, subjects['prototype_plate'])
                row['new_plate_intersection_mm3'] = v
                assert v < EPS_VOLUME
            checks[label] = row
        report['module_context_checks'][mod] = {
            'included_parts_count': len(local_parts), 'includes_reserves': True,
            'excluded': [mod + '_lidar_top_plate (replaced by prototype)'],
            'other_module_parts_excluded': 'Separated exploded module contexts, not final articulated whole-robot pose.',
            'checks': checks,
        }
        # Tool shaft access before installing the plate, with only local subassembly present.
        toolrows = []
        for i, tool in tools.items():
            tool = B.move(tool, dx=offset)
            subassembly = {'prototype_plate': subjects['prototype_plate'], mod + '_C1_BODY_OEM': sensor}
            subassembly.update({k: v for k, v in subjects.items() if k != 'prototype_plate'})
            hits = []
            for name, s in subassembly.items():
                if overlap_bounds(B.bounds(tool), B.bounds(s)):
                    v = common_volume(tool, s)
                    if v > EPS_VOLUME:
                        hits.append({'part': name, 'intersection_mm3': v})
            assert not hits, (mod, i, hits)
            roof_v = common_volume(tool, load(mod + '_upper_base'))
            toolrows.append({'hole': i, 'preassembly_subassembly_included': list(subassembly),
                             'preassembly_overlaps': hits, 'assembled_roof_intersection_mm3': roof_v,
                             'scope': 'Straight 6 mm diameter, 30 mm shaft only; no handle/fingers/real driver specification.'})
        report['tool_access'][mod] = toolrows
    assert sha(Path(__file__)) == generator_sha, 'Generator edited while running; rerun the final code.'
    # Export a single proven-common plate. Assembly-position STEP and printable-only STL are separate.
    BRepTools.Write_s(plate, str(OUT / 'C1_mount_plate_PROTOTYPE.brep'))
    B.export_step(OUT / 'C1_mount_plate_PROTOTYPE.step', {'C1_mount_plate_PROTOTYPE': plate}, 'C1 screw mount isolated prototype')
    back = read_parts(OUT / 'C1_mount_plate_PROTOTYPE.step')
    assert len(back) == 1 and back[0]['valid'] and B.n_solids(back[0]['shape']) == 1
    report['step_roundtrip_volume_error_mm3'] = abs(back[0]['volume'] - B.volume(plate))
    assert report['step_roundtrip_volume_error_mm3'] < 0.01
    print_shape = B.rot(plate, PIVOT, (0, 1, 0), -ANGLE)
    bb = B.bounds(print_shape)
    print_shape = B.move(print_shape, dx=-bb[0], dy=-bb[1], dz=-bb[2])
    report['stl'] = write_stl(print_shape, OUT / 'C1_mount_plate_PROTOTYPE_flat_bottom_down.stl')
    report['print_orientation'] = {'description': 'Inverse sensor tilt, then minimum XYZ translated to zero; continuous lower plane on Z=0.',
                                   'translation_after_inverse_tilt_mm': [-bb[0], -bb[1], -bb[2]],
                                   'qualified': False,
                                   'support_issue': 'Four 6.4 mm roof-boss pockets have short bridging ceilings. Slicer/bridge quality and pocket clearance require a print trial; no support-free qualification.',
                                   'critical_surfaces': 'Bearing seat flatness, 3 mm normal thickness and 2.9 mm trial holes need physical verification.'}
    inputs['consumed_cache_sha256'] = source_hashes
    report['source_metadata_consistency'] = source_metadata_checks
    (OUT / 'design-inputs.json').write_text(json.dumps(inputs, ensure_ascii=False, indent=2) + '\n')
    (OUT / 'verification.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    files = ['C1_mount_plate_PROTOTYPE.brep', 'C1_mount_plate_PROTOTYPE.step',
             'C1_mount_plate_PROTOTYPE_flat_bottom_down.stl', 'design-inputs.json', 'verification.json']
    manifest = {'manufacturing_release': False, 'physical_test_pass': False,
                'files': [{'file': f, 'sha256': sha(OUT / f)} for f in files]}
    (OUT / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    assert sha(CAD / 'model-index.json') == INDEX_SHA and sha(CAD / 'MASCOT.step') == SOURCE_STEP_SHA
    for name, digest in source_hashes.items():
        assert sha(CAD / 'cache' / (name + '.brep')) == digest, 'Production cache changed during run'
    assert sha(Path(__file__)) == generator_sha, 'Generator edited while running; rerun the final code.'
    print(json.dumps({'output': str(OUT), 'shared_plate': True, 'module_contexts': list(MODULES),
                      'volume_mm3': report['volume_mm3'], 'stl': report['stl'],
                      'manufacturing_release': False}, indent=2))


if __name__ == '__main__':
    main()
