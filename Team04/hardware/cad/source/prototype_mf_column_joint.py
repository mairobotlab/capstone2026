"""Isolated male-up column/captive-nut joint candidate; no production edits.

All bought-part numbers below are explicit design candidates, not measurements.
Run with the mascot Python environment. Output is for review and fit trials only.
"""
from pathlib import Path
import hashlib
import ast
import copy
import json
import math
import struct
import sys

import numpy as np
import trimesh
import cadlib as B
from support_free import read, unify
from step_io import read_parts
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.StlAPI import StlAPI_Writer
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

CAD = Path(__file__).resolve().parents[1]
OUT = CAD / 'prototypes/mf-column-joint'
MASTER_SHA = 'a981a0133f095adbbbda7b63b49c813b758cbc05c84323756cb8e1839a5234f7'
INDEX_SHA = '0a4fa541e46027846d09c2a4c90ccb7bc0a37d77fa84ddc7f54ba20f41d7dcb2'
ROOF_SHA = {
    'HEAD_upper_base': '142b4b25646c9fe0d56b9c64e738feca9a008f55ed996e8aed7f1e16a2e206a3',
    'CHEST_upper_base': '3996539fc12c6a3da95d824cecc6d2ebaf5666e20368ed2f968476565fa6b6df',
    'ABDOMEN_upper_base': '8fa5cec2535bb03b405af9dc4031c44d436b2f8671d876c3228a524ad715b106',
}
MODULES = {'HEAD': 0, 'CHEST': 150, 'ABDOMEN': 300}
XY = [(5, 74), (92, 53), (112, 53), (5, -74), (92, -53), (112, -53)]
P = {
    'column_shoulder_length_mm': 50.0, 'column_reference_across_flats_mm': 5.0,
    'male_stud_length_mm': 6.0, 'male_thread_nominal_diameter_mm': 3.0,
    'female_usable_thread_depth_mm': None,
    'female_reference_bore_diameter_mm': 3.0, 'female_reference_bore_depth_mm': 4.5,
    'nut_across_flats_mm': 5.5, 'nut_thickness_mm': 2.4,
    'hex_pocket_across_flats_mm': 5.8, 'collar_outer_diameter_mm': 9.0,
    'collar_top_z_mm': 69.3, 'minimum_added_collar_wall_budget_mm': 1.1,
    'column_rotation_capacity_diameter_mm': 7.0,
    'actual_measured_column_dimensions': None, 'actual_measured_nut_dimensions': None,
}
EPS = 1e-3


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def hexz(x, y, af, z0, z1):
    r = af / math.sqrt(3)
    return B.prism_xy([(x + r * math.cos(math.radians(a)), y + r * math.sin(math.radians(a)))
                       for a in range(30, 390, 60)], z0, z1)


def overlap(a, b, pad=0):
    return all(min(a[k + 3], b[k + 3]) - max(a[k], b[k]) > -pad for k in range(3))


def volume_common(a, b):
    v = B.common_volume(a, b)
    if v is None:
        raise RuntimeError('Boolean Common failed')
    return max(0.0, v)


def dist(a, b):
    op = BRepExtrema_DistShapeShape(a, b)
    if not op.IsDone():
        raise RuntimeError('Distance failed')
    return op.Value()


def bore_top(shape, x, y):
    found = []
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        f = TopoDS.Face(ex.Current())
        a = BRepAdaptor_Surface(f)
        if a.GetType() == GeomAbs_Cylinder:
            c = a.Cylinder()
            q = c.Location()
            if abs(q.X() - x) < 1e-7 and abs(q.Y() - y) < 1e-7 and abs(c.Radius() - 3.65) < 1e-7:
                b = B.bounds(f)
                if abs(b[2] - 66.5) < 1e-7:
                    found.append(b[5])
        ex.Next()
    if len(found) != 1 or min(abs(found[0] - z) for z in (68, 74)) > 1e-7:
        raise ValueError(('Unexpected original column counterbore', x, y, found))
    return found[0]


def modify_roof(original, module, offset):
    s = original
    joints = []
    for xl, y in XY:
        x = offset + xl
        oldtop = bore_top(original, x, y)
        top = P['collar_top_z_mm']
        # Refill the existing round cavity before cutting a smaller hex pocket.
        # A hex cutter alone inside the larger round hole would restrain nothing.
        s = B.fuse(s, B.cylz(x, y, 66.5, 3.65, min(oldtop, top) - 66.5))
        if oldtop < P['collar_top_z_mm']:
            s = B.fuse(s, B.cylz(x, y, oldtop, P['collar_outer_diameter_mm'] / 2, top - oldtop))
        pocket = hexz(x, y, P['hex_pocket_across_flats_mm'], 66.5, top + 0.01)
        s = B.cut(s, pocket)
        assert volume_common(pocket, s) < EPS
        joints.append({'module': module, 'xy_local_mm': [xl, y], 'xy_world_mm': [x, y],
                       'original_counterbore_top_z_mm': oldtop, 'candidate_pocket_top_z_mm': top,
                       'nut_bearing_z_mm': 66.5, 'candidate_pocket_depth_mm': top - 66.5,
                       'added_collar': oldtop < top,
                       'retained_round_entrance_height_mm': max(0.0, oldtop - top),
                       'requires_staged_nut_insertion': module in ('HEAD', 'CHEST') and (xl, y) == (112, -53)})
    s = unify(s)
    assert BRepCheck_Analyzer(s).IsValid() and B.n_solids(s) == 1
    removed = B.volume(original) - volume_common(original, s)
    assert abs(removed) < EPS, ('Original roof material unexpectedly removed', removed)
    return s, joints, removed


def references(row):
    x, y = row['xy_world_mm']
    body = hexz(x, y, P['column_reference_across_flats_mm'], 14, 64)
    stud = B.cylz(x, y, 64, P['male_thread_nominal_diameter_mm'] / 2, P['male_stud_length_mm'])
    column = B.cut(B.fuse(body, stud),
                   B.cylz(x, y, 13, P['female_reference_bore_diameter_mm'] / 2,
                          P['female_reference_bore_depth_mm'] + 1))
    nut = B.cut(hexz(x, y, P['nut_across_flats_mm'], 66.5, 66.5 + P['nut_thickness_mm']),
                B.cylz(x, y, 65.5, 1.5, P['nut_thickness_mm'] + 2))
    rotation = B.cylz(x, y, 14, P['column_rotation_capacity_diameter_mm'] / 2, 50)
    return column, nut, rotation


def write_stl(shape, path):
    BRepMesh_IncrementalMesh(shape, 0.01, False, 0.15, True)
    writer = StlAPI_Writer()
    writer.ASCIIMode = False
    assert writer.Write(shape, str(path))
    raw = path.read_bytes()
    count = struct.unpack_from('<I', raw, 80)[0]
    assert len(raw) == 84 + count * 50
    triangles = np.array([struct.unpack_from('<12fH', raw, 84 + 50 * i)[3:12]
                          for i in range(count)]).reshape(-1, 3, 3)
    vertices, ids = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
    mesh = trimesh.Trimesh(vertices=vertices, faces=ids.reshape(-1, 3), process=False)
    assert mesh.is_watertight and mesh.is_winding_consistent and mesh.is_volume
    assert len(mesh.split(only_watertight=False)) == 1
    assert np.allclose(mesh.bounds, np.array(B.bounds(shape)).reshape(2, 3), rtol=0, atol=0.011)
    error = abs(mesh.volume - B.volume(shape)) / B.volume(shape)
    assert error < 0.001
    return {'watertight': True, 'connected_components': 1, 'consistent_winding': True,
            'triangles': count, 'volume_mm3': float(mesh.volume), 'brep_volume_mm3': B.volume(shape),
            'relative_volume_error': error, 'mesh_linear_deflection_mm': 0.01,
            'mesh_angular_deflection_rad': 0.15, 'raw_stl_exact_vertex_merge_only': True,
            'bounds_mm': mesh.bounds.tolist()}


def qualify_operation_contexts(report):
    """Keep installed geometry strict; apply rotation only to bare-roof preassembly."""
    report = copy.deepcopy(report)
    sequence_conflicts = []
    for check in report['joint_context_checks']:
        if check['label'] != 'column_rotation_capacity':
            continue
        original = copy.deepcopy(check)
        sequence_conflicts += [dict(joint=check['joint'], **v) for v in check['intersections']
                               if v['part'] != 'modified_upper_base']
        check['all_installed_context_diagnostic'] = original
        check['operation_context'] = 'Detached upper roof and column only; before lower chassis, cables, electronics and lower bolts are installed.'
        check['intersections'] = [v for v in check['intersections'] if v['part'] == 'modified_upper_base']
        check['nearby_distances_mm'] = [v for v in check['nearby_distances_mm'] if v['part'] == 'modified_upper_base']
    failures = [q for q in report['roof_context_checks'].values() if q['intersections']]
    failures += [q for q in report['joint_context_checks'] if q['intersections']]
    report['failure_count'] = len(failures)
    report['failures'] = failures
    report['rotation_conflicts_if_attempted_in_fully_installed_chassis'] = sequence_conflicts
    report['preassembly_required'] = True
    report['notes'].append('Diameter7 rotation capacity is verified only with the detached upper roof before chassis/cables/electronics/lower bolts. Six installed motor-plug reserve intersections are retained as assembly-sequence conflicts. Installed AF5 nominal body is separately tested against all reserves; actual body cross-section is unmeasured.')
    return report


def reuse_context_audit(generator_sha, roofs, rows, hashes, baselines):
    """Reuse exact immutable geometry checks, reclassifying operation context only."""
    path = OUT / 'full-context-audit-original.json'
    snapshot = OUT / 'audited-generator-snapshot.py.txt'
    old = json.loads(path.read_text())
    assert sha(snapshot) == old['generator_sha256']
    assert old['source_step_sha256'] == MASTER_SHA and old['source_index_sha256'] == INDEX_SHA
    assert old['parameters'] == P and old['joints'] == rows
    old_ast, new_ast = ast.parse(snapshot.read_text()), ast.parse(Path(__file__).read_text())
    def function(tree, name):
        return ast.dump(next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == name), include_attributes=False)
    checked_functions = ['hexz', 'bore_top', 'modify_roof', 'references', 'write_stl', 'volume_common']
    assert all(function(old_ast, n) == function(new_ast, n) for n in checked_functions)
    for name, value in old['source_cache_sha256'].items():
        assert sha(CAD / 'cache' / (name + '.brep')) == value
    for mod, roof in roofs.items():
        delta = B.volume(roof) - B.volume(read(mod + '_upper_base'))
        assert abs(delta - old['roof_changes'][mod]['added_material_mm3']) < 1e-6
    assert len(old['joint_context_checks']) == 54 and len(old['nut_insertion_swept_envelope_checks']) == 18
    assert all(v['roof_intersection_mm3'] < EPS for row in old['nut_insertion_swept_envelope_checks'] for v in row['swept_envelope_checks'])
    report = qualify_operation_contexts(old)
    report['generator_sha256'] = generator_sha
    report['reused_audit_proof'] = {'file': path.name, 'sha256': sha(path),
        'audited_generator_snapshot': snapshot.name, 'audited_generator_sha256': sha(snapshot),
        'geometry_functions_AST_identical': checked_functions,
        'all_original_cache_hashes_reverified': True,
        'reason': 'No geometry changed. Rotation operation is restricted to detached-roof preassembly; installed nominal-body and all roof collision proofs remain unchanged.'}
    hashes.update(old['source_cache_sha256'])
    baselines.update(old['metadata_numerical_checks'])
    return report


def main():
    generator_sha = sha(Path(__file__))
    assert sha(CAD / 'model-index.json') == INDEX_SHA
    assert sha(CAD / 'MASCOT.step') == MASTER_SHA
    m = json.loads((CAD / 'model-index.json').read_text())
    assert m['source_step_sha256'] == MASTER_SHA and m['revision'] == 'R36J'
    assert P['column_shoulder_length_mm'] == 50, 'Other shoulder lengths require a full chassis datum revision.'
    wall = P['collar_outer_diameter_mm'] / 2 - P['hex_pocket_across_flats_mm'] / math.sqrt(3)
    assert wall >= P['minimum_added_collar_wall_budget_mm']
    assert P['male_stud_length_mm'] > 2.5 + P['nut_thickness_mm']
    OUT.mkdir(parents=True, exist_ok=True)
    loaded, hashes, baselines = {}, {}, {}

    def load(name):
        if name not in loaded:
            path = CAD / 'cache' / (name + '.brep')
            hashes[name] = sha(path)
            if name in ROOF_SHA:
                assert hashes[name] == ROOF_SHA[name]
            s = read(name)
            q = m['parts'][name]
            assert BRepCheck_Analyzer(s).IsValid()
            assert np.allclose(B.bounds(s), q['bounds_mm'], rtol=0, atol=1e-6)
            numerical_delta = B.volume(s) - q['volume_mm3']
            assert abs(numerical_delta) < max(1e-3, abs(q['volume_mm3']) * 1e-6)
            baselines[name] = {'volume_delta_from_index_mm3': numerical_delta}
            loaded[name] = s
        return loaded[name]

    roofs, rows, roof_changes = {}, [], {}
    for mod, off in MODULES.items():
        print('Building roof', mod, flush=True)
        roof, rr, removed = modify_roof(load(mod + '_upper_base'), mod, off)
        roofs[mod] = roof
        rows += rr
        roof_changes[mod] = {'removed_original_volume_mm3': removed,
                             'added_material_mm3': B.volume(roof) - B.volume(load(mod + '_upper_base')),
                             'brep_valid': True, 'solids': 1}
    assert sum(r['added_collar'] for r in rows) == 13
    refs = {}
    for r in rows:
        xl, y = r['xy_local_mm']
        key = f"{r['module']}_{xl}_{y}"
        refs[key] = references(r)

    def check_shape(shape, candidates, label):
        b = B.bounds(shape)
        intersections, nearby = [], []
        for name, other in candidates.items():
            c = B.bounds(other)
            if overlap(b, c):
                v = volume_common(shape, other)
                if v > EPS:
                    intersections.append({'part': name, 'volume_mm3': v})
            if label != 'modified_upper_base' and overlap(b, c, 5):
                nearby.append({'part': name, 'distance_mm': dist(shape, other)})
        return {'label': label, 'intersections': intersections, 'nearby_distances_mm': nearby}

    if '--reuse-context-audit' in sys.argv:
        print('Reusing hash-bound full context audit; deriving preassembly qualification', flush=True)
        report = reuse_context_audit(generator_sha, roofs, rows, hashes, baselines)
    else:
        contexts = {}
        roof_checks = {}
        for mod in MODULES:
            # All physical parts and explicit RESERVE spaces are included. Replaced
            # FF columns and upper bolts are excluded, not mistaken for obstructions.
            nn = {n: q for n, q in m['parts'].items() if q['module'] == mod and
                  q['role'] not in ('structure_standoff', 'structure_upper_bolt') and n != mod + '_upper_base'}
            print('Checking roof context', mod, len(nn), flush=True)
            contexts[mod] = {n: load(n) for n in nn}
            roof_checks[mod] = check_shape(roofs[mod], contexts[mod], 'modified_upper_base')
        joint_checks, insertion_checks, antirotation_checks = [], [], []
        for r in rows:
            mod = r['module']
            xl, y = r['xy_local_mm']
            key = f'{mod}_{xl}_{y}'
            print('Checking joint', key, flush=True)
            column, nut, rotation = refs[key]
            lower_bolt = f'{mod}_lower_M3x8_{xl}_{y}'
            context = dict(contexts[mod])
            context['modified_upper_base'] = roofs[mod]
            for role, sh in [('column_nominal_reference', column), ('nut', nut), ('column_rotation_capacity', rotation)]:
                # The rotation cylinder is a body sweep, not hollow hardware; the
                # lower bolt is installed only after the column has been rotated.
                checked = {n: s for n, s in context.items() if role != 'column_rotation_capacity' or n != lower_bolt}
                joint_checks.append({'joint': key, 'excluded_own_lower_bolt': lower_bolt if role == 'column_rotation_capacity' else None,
                                     'reason': 'Rotation capacity checked before lower bolt insertion.' if role == 'column_rotation_capacity' else None,
                                     **check_shape(sh, checked, role)})
            assert volume_common(column, nut) < EPS
            xw, yw = r['xy_world_mm']
            # Exact vertical translation sweeps use the outside of the nut. The
            # central thread hole is deliberately filled to make a conservative
            # bare-roof collision test, not an assumed clearance.
            if r['requires_staged_nut_insertion']:
                vertical_low = hexz(xw, yw, P['nut_across_flats_mm'], 66.5, 72.4)
                vertical_high = B.move(B.rot(hexz(xw, yw, P['nut_across_flats_mm'], 70, 90),
                                            (xw, yw, 70), (0, 0, 1), 30), dy=0.3)
                # Entire disk bounds every recenter/rotation while the nut bottom
                # stays Z70: r(nut)+0.3 remains inside the original R3.65 entrance.
                middle_radius = P['nut_across_flats_mm'] / math.sqrt(3) + 0.3
                middle_capacity = B.cylz(xw, yw, 70, middle_radius, P['nut_thickness_mm'])
                swept = [('centered lift to nut bottom Z70', vertical_low),
                         ('rotation/recenter capacity at Z70', middle_capacity),
                         ('30deg nut plus Y0.3 vertical insertion', vertical_high)]
                path = 'Insert at 30deg and Y+0.3 offset; lower nut bottom to Z70; recenter and rotate to 0deg; lower to Z66.5 seat. Reverse to remove, before servo M4 hardware.'
            else:
                swept = [('centered straight vertical insertion', hexz(xw, yw, P['nut_across_flats_mm'], 66.5, 90))]
                path = 'Centered straight vertical insertion at 0deg before electronics and columns.'
            sweep_checks = [{'stage': label, 'roof_intersection_mm3': volume_common(sh, roofs[mod]),
                             'roof_distance_mm': dist(sh, roofs[mod])} for label, sh in swept]
            assert all(q['roof_intersection_mm3'] < EPS for q in sweep_checks), (key, sweep_checks)
            insertion_checks.append({'joint': key, 'bare_roof_only': True, 'path': path,
                                     'swept_envelope_checks': sweep_checks,
                                     'physical_assembly_access_confirmed': False})
            xw, yw = r['xy_world_mm']
            angles = [-30, -10, 0, 10, 30]
            vv = [volume_common(B.rot(nut, (xw, yw, 66.5), (0, 0, 1), a), roofs[mod]) for a in angles]
            assert vv[2] < EPS and all(vv[i] > EPS for i in (0, 1, 3, 4))
            antirotation_checks.append({'joint': key, 'sampled_angles_deg': angles, 'intersection_mm3': vv,
                                        'meaning': 'Geometric restraint at sampled rotations, not torque or strength qualification.'})
        failures = [x for x in roof_checks.values() if x['intersections']]
        failures += [x for x in joint_checks if x['intersections']]
        # No exports are offered as usable geometry if a checked context collides.
        report = {'manufacturing_release': False, 'physical_fit_pass': False,
                  'source_step_sha256': MASTER_SHA, 'source_index_sha256': INDEX_SHA,
                  'generator_sha256': generator_sha, 'parameters': P,
                  'new_collar_minimum_nominal_corner_wall_mm': wall,
                  'collar_minimum_nominal_distance_to_original_outer_x_edge_mm': 5 - P['collar_outer_diameter_mm'] / 2,
                  'column_rotation_capacity_maximum_hex_af_mm': P['column_rotation_capacity_diameter_mm'] * math.cos(math.pi / 6),
                  'female_usable_depth_requirement_mm': 4.1,
                  'male_tip_above_nominal_nut_mm': P['male_stud_length_mm'] - 2.5 - P['nut_thickness_mm'],
                  'roof_changes': roof_changes, 'joints': rows, 'roof_context_checks': roof_checks,
                  'joint_context_checks': joint_checks, 'nut_insertion_swept_envelope_checks': insertion_checks,
                  'finite_nut_antirotation_checks': antirotation_checks, 'failure_count': len(failures),
                  'failures': failures, 'source_cache_sha256': hashes, 'metadata_numerical_checks': baselines,
                  'notes': ['Full roof CAD is modified only in this isolated output folder.',
                            'Full-roof context uses exact Common for every overlapping AABB; optional expensive whole-roof distances are omitted. Local joint distances are retained.',
                            'Nominal M3 AF5.5/thickness2.4 nut, stud6/body50/AF5 are candidate reference dimensions, not measured FIT0064 data.',
                            'Female lower hole is only a nominal diameter3/depth4.5 collision reference; actual usable depth, thread form and bottoming remain unknown.',
                            'Column rotation cylinder diameter7 is design capacity, not a measured body diameter.',
                            'Bare-roof preassembly is necessary; top nut insertion is not tested through installed electronics.',
                            'Explicit nominal swept envelopes cover prescribed nut paths; finite angular samples only check geometric antirotation. Hands, actual tools, tolerances, torque, heat, creep and vibration are unqualified.',
                            'Reserve shapes are checked but unmodeled actual cables/connectors are not validated.']}
        report = qualify_operation_contexts(report)

    failures = report['failures']
    (OUT / 'verification.json').write_text(json.dumps(report, indent=2) + '\n')
    assert not failures, f'{len(failures)} applied-operation context collisions: inspect verification.json'

    files, stls = [], {}
    assembly = {}
    mapping = {'replacements': {}, 'removed_parts': [], 'added_parts': {}, 'print_files': {},
               'status': 'NOMINAL_CANDIDATE_NOT_FINAL', 'manufacturing_release': False}
    for mod, off in MODULES.items():
        name = mod + '_upper_base_MF_CANDIDATE'
        roof = roofs[mod]
        brep = OUT / (name + '.brep')
        BRepTools.Write_s(roof, str(brep))
        step = OUT / (name + '.step')
        B.export_step(step, {name: roof}, 'Isolated MF column roof candidate')
        back = read_parts(step)
        assert len(back) == 1 and back[0]['valid'] and B.n_solids(back[0]['shape']) == 1
        assert abs(back[0]['volume'] - B.volume(roof)) < 0.01
        # Same roof-underside-down orientation as production, only translate.
        b = B.bounds(roof)
        printable = B.move(roof, dx=-b[0], dy=-b[1], dz=-64)
        stl = OUT / (name + '_underside_down.stl')
        stls[stl.name] = write_stl(printable, stl)
        files += [brep, step, stl]
        assembly[name] = roof
        mapping['replacements'][mod + '_upper_base'] = brep.name
        mapping['print_files'][mod + '_upper_base'] = stl.name
    for key, (col, nut, _) in refs.items():
        mod, xl, y = key.split('_')
        mapping['removed_parts'] += [f'{mod}_structure_FF_M3_L50_{xl}_{y}', f'{mod}_upper_M3x8_{xl}_{y}']
        for suffix, sh, role in [('_MF_column_ref', col, 'structure_standoff'), ('_M3_nut_ref', nut, 'structure_upper_nut')]:
            name = key + suffix
            assembly[name] = sh
            path = OUT / (name + '.brep')
            BRepTools.Write_s(sh, str(path))
            files.append(path)
            mapping['added_parts'][name] = {'file': path.name, 'kind': 'HARDWARE_REF', 'role': role, 'module': mod,
                'note': 'Nominal design reference; actual FIT0064 dimensions unmeasured. See design-inputs.json.'}
    refstep = OUT / 'MF_roofs_and_fastener_references.step'
    B.export_step(refstep, assembly, 'Candidate MF columns and captive nuts; all stock dimensions unverified')
    files.append(refstep)
    # Shallow coupon includes the newly added full-height collar; deep coupon
    # confirms insertion into the narrow pocket without a socket wrench.
    for name, crop in [('shallow_joint_trial', [84, 45, 63, 100, 61, 80]),
                       ('deep_joint_trial', [-3, -82, 63, 13, -66, 80]),
                       ('servo_adjacent_deep_joint_trial', [103, -66, 63, 122, -44, 82])]:
        x0, y0, z0, x1, y1, z1 = crop
        trial = B.common(roofs['HEAD'], B.box(x0, x1, y0, y1, z0, z1))
        assert BRepCheck_Analyzer(trial).IsValid() and B.n_solids(trial) == 1
        b = B.bounds(trial)
        trial = B.move(trial, dx=-b[0], dy=-b[1], dz=-64)
        path = OUT / (name + '_CANDIDATE.stl')
        stls[path.name] = write_stl(trial, path)
        files.append(path)
    report['export_stl_checks'] = stls
    report['source_cache_sha256'] = hashes
    (OUT / 'verification.json').write_text(json.dumps(report, indent=2) + '\n')
    (OUT / 'design-inputs.json').write_text(json.dumps({'status': 'NOMINAL_CANDIDATE_NOT_FINAL',
        'confirmed_physical_fact': 'User confirms FIT0064 has one male end and one female end.',
        'parameters': P, 'source_step_sha256': MASTER_SHA, 'source_index_sha256': INDEX_SHA,
        'manufacturing_release': False}, indent=2) + '\n')
    (OUT / 'replacements.json').write_text(json.dumps(mapping, indent=2) + '\n')
    files += [OUT / 'verification.json', OUT / 'design-inputs.json', OUT / 'replacements.json']
    if 'reused_audit_proof' in report:
        files += [OUT / 'full-context-audit-original.json', OUT / 'audited-generator-snapshot.py.txt']
    assert sha(Path(__file__)) == generator_sha
    assert sha(CAD / 'MASCOT.step') == MASTER_SHA and sha(CAD / 'model-index.json') == INDEX_SHA
    assert all(sha(CAD / 'cache' / (n + '.brep')) == h for n, h in hashes.items())
    (OUT / 'manifest.json').write_text(json.dumps({'manufacturing_release': False,
        'generator_sha256': generator_sha,
        'files': [{'file': p.name, 'sha256': sha(p)} for p in files]}, indent=2) + '\n')
    print(json.dumps({'output': str(OUT), 'context_failures': len(failures), 'modified_roofs': 3,
        'joints': len(rows), 'new_collars': 13, 'wall_mm': wall, 'manufacturing_release': False}, indent=2))


if __name__ == '__main__':
    main()
