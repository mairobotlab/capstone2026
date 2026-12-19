"""Compose independently audited arrival-fit experiments without replacing R36J.

The full review STEP uses Pi5 space references on every module as one envelope
case, NOT as an allocation of the user's boards. Pi4 alternatives are separate.
Unverified purchased-part dimensions and physical tests remain unqualified.
"""
from pathlib import Path
import gzip
import hashlib
import json
import shutil
import struct
import numpy as np
import trimesh

import cadlib as B
from step_io import read_parts
from audit_motor_mount import read_checked
from prototype_pi45_layout import build_variant, OLD_RESERVES
from prototype_c1_screw_mount import tilted, HOLES
from OCP.BRep import BRep_Builder
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepTools import BRepTools
from OCP.TopoDS import TopoDS_Shape
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer

CAD = Path(__file__).resolve().parents[1]
OUT = CAD / 'prototypes/arrival-fit-candidate'
BASE_SHA = 'a981a0133f095adbbbda7b63b49c813b758cbc05c84323756cb8e1839a5234f7'
INDEX_SHA = '0a4fa541e46027846d09c2a4c90ccb7bc0a37d77fa84ddc7f54ba20f41d7dcb2'
MODULES = {'HEAD': 0, 'CHEST': 150, 'ABDOMEN': 300}
EPS = .001


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def load_brep(p):
    s = TopoDS_Shape()
    assert BRepTools.Read_s(s, str(p), BRep_Builder())
    assert BRepCheck_Analyzer(s).IsValid(), str(p)
    return s


def overlap(a, b):
    return all(min(a[k + 3], b[k + 3]) - max(a[k], b[k]) > 1e-5 for k in range(3))


def cv(a, b):
    v = B.common_volume(a, b)
    assert v is not None, 'Boolean failure is not a passing check'
    return max(0., v)


def verify_bundle(folder, generator):
    manifest = json.loads((folder / 'manifest.json').read_text())
    for row in manifest['files']:
        assert sha(folder / row['file']) == row['sha256'], row['file']
    design = json.loads((folder / 'design-inputs.json').read_text())
    assert design['source_step_sha256'] == BASE_SHA and design['source_index_sha256'] == INDEX_SHA
    assert design.get('generator_sha256', manifest.get('generator_sha256')) == sha(CAD / 'source' / generator)


def repair_flap_mesh(src, dest, shape):
    """Join the known sub-micron R36J seam; preserve nominal CAD geometry.

    Quantization supplies vertex identity only. The first original coordinate
    in each bin is retained, with a strict maximum displacement check. Export
    is re-read using exact float32 vertex identity, without automatic repair.
    """
    raw = src.read_bytes()
    count = struct.unpack_from('<I', raw, 80)[0]
    tri = np.array([struct.unpack_from('<12fH', raw, 84 + 50 * i)[3:12] for i in range(count)]).reshape(-1, 3, 3)
    flat = tri.reshape(-1, 3)
    _, first, ids = np.unique(np.round(flat, 5), axis=0, return_index=True, return_inverse=True)
    v = flat[first]
    movement = float(np.linalg.norm(v[ids] - flat, axis=1).max())
    assert 0 < movement < 1e-5
    f = ids.reshape(-1, 3)
    m = trimesh.Trimesh(vertices=v, faces=f, process=False)
    assert m.is_watertight and m.is_winding_consistent and len(m.split()) == 1
    baseline_layout = json.loads((CAD.parent / 'print/layout/layout-checks.json').read_text())
    row = next(r for plate in baseline_layout['modules'] for r in plate['rows'] if r['name'] == 'HEAD_gate_flap')
    assert row['source_stl_sha256'] == sha(src)
    rotation = np.array(row['rotation_matrix'])
    m.vertices = m.vertices @ rotation.T
    m.vertices -= m.vertices.min(axis=0)
    m.export(dest, file_type='stl')
    data = dest.read_bytes()
    assert struct.unpack_from('<I', data, 80)[0] == count
    exported = np.array([struct.unpack_from('<12fH', data, 84 + 50 * i)[3:12] for i in range(count)]).reshape(-1, 3)
    vv, ff = np.unique(exported, axis=0, return_inverse=True)
    got = trimesh.Trimesh(vertices=vv, faces=ff.reshape(-1, 3), process=False)
    assert got.is_watertight and got.is_winding_consistent and len(got.split()) == 1
    relative_error = abs(got.volume - B.volume(shape)) / B.volume(shape)
    assert relative_error < .001
    return {'source_stl_sha256': sha(src), 'candidate_stl_sha256': sha(dest),
            'method': 'Five-decimal identity bins; first original vertex retained; no triangle added/deleted.',
            'maximum_vertex_displacement_before_rigid_orientation_mm': movement,
            'triangles_before_and_after': count, 'cad_geometry_changed': False,
            'raw_export_watertight': True, 'consistent_winding': True, 'connected_components': 1,
            'relative_volume_error_from_BREP': relative_error,
            'print_rotation_matrix': row['rotation_matrix']}


def main():
    generator_sha = sha(Path(__file__))
    print('Loading hash-bound baseline and audited BREP inputs', flush=True)
    assert sha(CAD / 'MASCOT.step') == BASE_SHA
    assert sha(CAD / 'model-index.json') == INDEX_SHA
    base = json.loads((CAD / 'model-index.json').read_text())
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / 'stl').mkdir(exist_ok=True)
    (OUT / 'changed-brep').mkdir(exist_ok=True)
    shapes = {n: read_checked(n, base) for n in base['parts']}
    baseline_cache_hashes = {n: sha(CAD / 'cache' / (n + '.brep')) for n in base['parts']}
    assert set(shapes) == set(base['parts'])
    meta = {n: dict(q, inherited_R36J=True) for n, q in base['parts'].items()}
    original_shapes = dict(shapes)
    modified_prints, source_prints, removed, inputs = {}, {}, [], {}

    for folder in ['motor-can-clamp-p1', 'mf-column-joint']:
        source = CAD / 'prototypes' / folder
        if folder == 'motor-can-clamp-p1':
            audit = json.loads((source / 'prototype-manifest.json').read_text())
            assert audit['generator_sha256'] == sha(CAD / 'source/prototype_motor_can_clamp.py')
            for row in audit['printed_replacements']:
                assert sha(source / row['brep']) == row['brep_sha256']
                assert sha(source / row['stl']) == row['stl_sha256']
            for row in audit['hardware_policy']['replace_candidate_nuts'] + audit['hardware_policy']['supplier_surface_overlays']:
                assert sha(source / row['brep']) == row['sha256']
            inputs[str((source / 'prototype-manifest.json').relative_to(CAD))] = sha(source / 'prototype-manifest.json')
        else:
            verify_bundle(source, 'prototype_mf_column_joint.py')
        patch = json.loads((source / 'replacements.json').read_text())
        assert patch.get('source_step_sha256', BASE_SHA) == BASE_SHA
        inputs[str((source / 'replacements.json').relative_to(CAD))] = sha(source / 'replacements.json')
        for n, rel in patch['replacements'].items():
            assert n in shapes, n
            p = source / rel
            inputs[str(p.relative_to(CAD))] = sha(p)
            shapes[n] = load_brep(p)
            meta[n].update(inherited_R36J=False, arrival_fit_source=folder)
            meta[n].update(patch.get('replacement_metadata', {}).get(n, {}))
            if folder == 'mf-column-joint' and meta[n]['role'] == 'upper_base':
                meta[n]['note'] = ('Candidate MF-column roof:18 sites across three modules with AF5.8x2.8 captive-nut pockets;13 OD9 collars toZ69.3;deep passages preserved. HEAD/CHEST local112,-53 require staged preassembly nut insertion. Actual FIT0064/nut dimensions and structural load qualification pending.')
            if meta[n]['kind'] == 'PRINT':
                assert B.n_solids(shapes[n]) == 1
                modified_prints[n] = shapes[n]
        for n in patch.get('removed_parts', []):
            assert n in shapes, n
            shapes.pop(n)
            meta.pop(n)
            removed.append(n)
        for n, q in patch.get('added_parts', {}).items():
            assert n not in shapes, n
            p = source / q['file']
            inputs[str(p.relative_to(CAD))] = sha(p)
            shapes[n] = load_brep(p)
            meta[n] = {**q, 'inherited_R36J': False, 'arrival_fit_source': folder}
        for n, rel in patch['print_files'].items():
            source_prints[n] = source / rel

    c1dir = CAD / 'prototypes/c1-screw-mount'
    verify_bundle(c1dir, 'prototype_c1_screw_mount.py')
    c1 = load_brep(c1dir / 'C1_mount_plate_PROTOTYPE.brep')
    inputs[str((c1dir / 'manifest.json').relative_to(CAD))] = sha(c1dir / 'manifest.json')
    for mod, dx in MODULES.items():
        n = mod + '_lidar_top_plate'
        shapes[n] = B.move(c1, dx=dx)
        modified_prints[n] = shapes[n]
        meta[n].update(inherited_R36J=False, arrival_fit_source='c1-screw-mount',
                       note='C1 candidate: continuous underside3mm below unchanged sensor base;4xØ2.9 sensor holes on43x43 pattern; original62x16 roof pattern/head seats retained withØ6.4 boss pockets. Candidate M2.5x6 sensor screws; actual print/fastener fit unqualified.')
        source_prints[n] = c1dir / 'C1_mount_plate_PROTOTYPE_flat_bottom_down.stl'
        for i, (x, y) in enumerate(HOLES, 1):
            # Smooth nominal shank/head envelopes; real thread and head form
            # are not inferred from a supplier SKU. Sensor insertion is 3 mm.
            shank = tilted(B.cylz(x, y, 72, 1.25, 6))
            head = tilted(B.cylz(x, y, 69.5, 2.5, 2.5))
            name = f'{mod}_C1_M2p5x6_DESIGN_REF_{i}'
            shapes[name] = B.move(B.fuse(shank, head), dx=dx)
            meta[name] = {'module': mod, 'kind': 'HARDWARE_REF', 'role': 'c1_sensor_fastener',
                          'inherited_R36J': False,
                          'note': 'Candidate M2.5x6; nominal insertion3, head envelopeØ5x2.5. Purchased M2.5x12 is unsuitable here. Actual head/length and thread engagement unqualified.'}

    pi_source = CAD / 'prototypes/pi45-common-layout'
    verify_bundle(pi_source, 'prototype_pi45_layout.py')
    inputs[str((pi_source / 'manifest.json').relative_to(CAD))] = sha(pi_source / 'manifest.json')
    pi_variants = {}
    for variant in ['Pi4', 'Pi5']:
        pi_variants[variant] = {}
        for mod, dx in MODULES.items():
            ss, mm = build_variant(variant, mod, dx, lambda n: original_shapes[n])
            pi_variants[variant].update(ss)
            if variant == 'Pi5':
                old = [n for n, q in meta.items() if q['module'] == mod and q['role'] in ['pi4', 'pi4_connector']]
                old += [mod + '_' + tail for tail in OLD_RESERVES]
                for n in old:
                    shapes.pop(n)
                    meta.pop(n)
                    removed.append(n)
                shapes.update(ss)
                meta.update(mm)

    assert len(modified_prints) == 18, sorted(modified_prints)
    assert sum(q['kind'] == 'PRINT' for q in meta.values()) == 24
    for n, s in shapes.items():
        solids = B.n_solids(s)
        meta[n].update(bounds_mm=B.bounds(s), volume_mm3=B.volume(s) if solids else None, solids=solids,
                       valid=bool(BRepCheck_Analyzer(s).IsValid()), physical_fit_qualified=False)
        if meta[n]['role'] in ['imu', 'imu_harness', 'power_converter']:
            meta[n]['arrival_fit_warning'] = ('Legacy generic GY-521 body/header is NOT an exact KS0170 model.'
                if meta[n]['role'] != 'power_converter' else 'Provisional housing reference only; UBEC is not yet purchased.')
    bb = {n: q['bounds_mm'] for n, q in meta.items()}
    print('Inputs prepared: checking added material and new references', flush=True)
    report = {'manufacturing_release': False, 'physical_fit_pass': False,
              'scope': 'Changed printed solids against assembled context, Pi4/Pi5 layout budgets, and inherited hook/gate movement sampled at1 degree. No actual force, temperature, print tolerance, cable deformation, optics or electrical operation qualification.',
              'baseline_step_sha256': BASE_SHA, 'generator_sha256': generator_sha,
              'source_files': inputs, 'baseline_cache_sha256': baseline_cache_hashes,
              'static': [], 'pi_variant_checks': [], 'motion': [],
              'classified_reference_overlaps': [], 'motion_layout_envelope_intersections': []}
    motor_dir = CAD / 'prototypes/motor-can-clamp-p1'
    surface_proof_file = motor_dir / 'motor-surface-motion-y-separation.json'
    surface_proof = json.loads(surface_proof_file.read_text())
    assert surface_proof['source_step_sha256'] == BASE_SHA and surface_proof['all_strictly_y_separated']
    for rel, expected in surface_proof['overlay_brep_sha256'].items():
        assert sha(motor_dir / rel) == expected
    report['motor_surface_motion_proof'] = {'file': str(surface_proof_file.relative_to(CAD)),
        'sha256': sha(surface_proof_file), 'pairs': len(surface_proof['pairs']),
        'minimum_y_separation_mm': surface_proof['minimum_pair']['y_separation_mm'],
        'scope': surface_proof['scope']}

    # Open supplier surfaces and RESERVE budgets are excluded here. Connector
    # DESIGN_ALLOWANCE envelopes remain as conservative external obstacles;
    # passing them is not an audit of detailed purchased electronics geometry.
    physical = [n for n, q in meta.items() if q['kind'] not in ['RESERVE', 'SURFACE_REFERENCE', 'SUPPLIER_SURFACE']]
    baseline_static = json.loads((CAD / 'verification/static-interference.json').read_text())
    assert baseline_static['source_step_sha256'] == BASE_SHA and baseline_static['pass_']
    inputs['verification/static-interference.json'] = sha(CAD / 'verification/static-interference.json')
    deltas = {}
    for n in physical:
        if meta[n].get('inherited_R36J', False):
            continue
        shape = B.cut(shapes[n], original_shapes[n]) if n in original_shapes else shapes[n]
        pieces = []
        ex = TopExp_Explorer(shape, TopAbs_SOLID)
        while ex.More():
            part = ex.Current()
            if B.volume(part) > EPS:
                pieces.append((part, B.bounds(part)))
            ex.Next()
        deltas[n] = pieces
    report['static_method'] = 'Hash-verified passing baseline static proof; each revised part added-material solid checked against current physical/reference context. Removed material cannot introduce a collision.'
    seen = set()
    revised_physical = [n for n in physical if not meta[n].get('inherited_R36J', False)]
    for n in revised_physical:
        for other in physical:
            pair = (n, other)
            if n == other or pair in seen:
                continue
            seen.add(pair)
            if any(overlap(b, bb[other]) for _, b in deltas[n]):
                v = sum(cv(s, shapes[other]) for s, b in deltas[n] if overlap(b, bb[other]))
                if v > EPS:
                    row = {'changed': n, 'other': other, 'volume_mm3': v}
                    roles = {meta[n]['role'], meta[other]['role']}
                    if meta[n]['module'] == meta[other]['module'] and roles == {'c1_sensor_fastener', 'lidar'}:
                        row['classification'] = 'Smooth nominal screw in sensor threaded region; no detailed thread or engagement certification.'
                        report['classified_reference_overlaps'].append(row)
                    elif meta[n]['module'] == meta[other]['module'] and roles == {'pi_common_layout'}:
                        row['classification'] = 'Internal approximate Pi component envelopes; see separate Pi layout report; not complete component fit.'
                        report['classified_reference_overlaps'].append(row)
                    else:
                        report['static'].append(row)
    report['static_pairs_considered'] = len(seen)
    print('Static delta checks complete:', len(report['static']), 'unclassified intersections', flush=True)

    # New column collars and the C1 plate are checked against BOTH Pi layouts,
    # irrespective of the as-yet-unassigned H/C/A Pi board models.
    for variant, refs in pi_variants.items():
        hits = []
        for n, s in modified_prints.items():
            for r, t in refs.items():
                if overlap(bb[n], B.bounds(t)):
                    v = cv(s, t)
                    if v > EPS:
                        hits.append({'printed_part': n, 'reference': r, 'volume_mm3': v})
        report['pi_variant_checks'].append({'variant': variant, 'intersections': hits})
    print('Both Pi variants checked; sampling moving parts', flush=True)

    # Only added material can introduce a collision with unchanged moving
    # parts. Reuse the hash-bound baseline motion proof and sample the deltas,
    # including changed hardware and new Pi reference envelopes.
    motion_obstacles = {}
    for mode in ['hook', 'gate']:
        p = CAD / 'verification' / (mode + '-motion.json')
        old_check = json.loads(p.read_text())
        assert old_check['source_step_sha256'] == BASE_SHA and old_check['pass_']
        inputs[str(p.relative_to(CAD))] = sha(p)
    for n in physical:
        if meta[n].get('inherited_R36J', False):
            continue
        for i, (s, bounds) in enumerate(deltas[n]):
            motion_obstacles[(n, i)] = (s, bounds)
    report['motion_method'] = 'Hash-verified passing baseline motion plus added-material deltas, including changed hardware and Pi5 design envelopes;1degree sampling.'
    report['motion_delta_solids'] = len(motion_obstacles)
    motion_spaces = {n: (s, B.bounds(s), variant) for variant, refs in pi_variants.items() for n, s in refs.items()}
    moving_count = 0
    for mode in ['hook', 'gate']:
        for mod, dx in MODULES.items():
            if (mode == 'hook' and mod == 'ABDOMEN') or (mode == 'gate' and mod == 'CHEST'):
                continue
            roles = ['hook', 'servo_wheel', 'horn_fastener'] if mode == 'hook' else ['gate', 'gate_wheel', 'gate_horn_fastener']
            moving = [n for n in physical if meta[n]['module'] == mod and meta[n]['role'] in roles]
            assert all(meta[n].get('inherited_R36J') and shapes[n].IsSame(original_shapes[n]) for n in moving)
            pivot = (dx + 132, 0, 88) if mode == 'hook' else (dx + (36.5 if mod == 'HEAD' else 135), 0, 60)
            for angle in range(76 if mode == 'hook' else 91):
                a = -angle if mode == 'hook' or mod == 'ABDOMEN' else angle
                for n in moving:
                    moving_count += 1
                    s = B.rot(shapes[n], pivot, (0, 1, 0), a)
                    bounds = B.bounds(s)
                    for (other, delta_i), (t, delta_bounds) in motion_obstacles.items():
                        if other == n:
                            continue
                        if overlap(bounds, delta_bounds):
                            v = cv(s, t)
                            if v > EPS:
                                report['motion'].append({'mode': mode, 'module': mod, 'angle_deg': a, 'moving': n, 'changed': other, 'delta_solid': delta_i, 'volume_mm3': v})
                    for other, (t, space_bounds, variant) in motion_spaces.items():
                        if overlap(bounds, space_bounds):
                            v = cv(s, t)
                            if v > EPS:
                                report['motion_layout_envelope_intersections'].append({'mode': mode, 'module': mod,
                                    'angle_deg': a, 'moving': n, 'envelope': other, 'variant': variant, 'volume_mm3': v})
    report['moving_shapes_sampled'] = moving_count
    report['pass_nominal_checks'] = not report['static'] and not report['motion'] and not report['motion_layout_envelope_intersections'] and not any(x['intersections'] for x in report['pi_variant_checks'])
    (OUT / 'combined-verification.json').write_text(json.dumps(report, indent=2) + '\n')
    assert report['pass_nominal_checks'], 'Combined nominal check failed; see combined-verification.json'

    print_rows = []
    old_prints = {q['name']: q for q in json.loads((CAD / 'print-manifest.json').read_text())['files']}
    for n, q in meta.items():
        if q['kind'] != 'PRINT':
            continue
        src = source_prints[n] if n in source_prints else CAD / old_prints[n]['file']
        if n not in source_prints:
            assert sha(src) == old_prints[n]['sha256']
        dest = OUT / 'stl' / (n + '.stl')
        if n == 'HEAD_gate_flap':
            report['mesh_repair'] = repair_flap_mesh(src, dest, shapes[n])
        else:
            shutil.copyfile(src, dest)
        print_rows.append({'name': n, 'module': q['module'], 'file': dest.relative_to(OUT).as_posix(),
                           'sha256': sha(dest), 'changed': n in modified_prints,
                           'already_oriented': n in modified_prints or n == 'HEAD_gate_flap',
                           'mesh_repaired': n == 'HEAD_gate_flap',
                           'manufacturing_release': False})
        if n in modified_prints:
            assert BRepTools.Write_s(shapes[n], str(OUT / 'changed-brep' / (n + '.brep')))
    (OUT / 'print-manifest.json').write_text(json.dumps({'manufacturing_release': False,
        'source_baseline_sha256': BASE_SHA, 'printed_count': len(print_rows), 'files': print_rows}, indent=2) + '\n')
    print('Combined geometry checks passed; writing full review STEP', flush=True)
    step = OUT / 'MASCOT_ARRIVAL_CANDIDATE.step'
    B.export_step(step, shapes, 'MASCOT_ARRIVAL_FIT_CANDIDATE_NOT_FINAL')
    readback = read_parts(step)
    assert len(readback) == len(shapes)
    assert {p['name'] for p in readback} == set(shapes)
    for p in readback:
        assert p['valid'], p['name']
        assert max(abs(a - b) for a, b in zip(p['bounds'], bb[p['name']])) < .001, p['name']
        if meta[p['name']]['solids']:
            assert abs(p['volume'] - meta[p['name']]['volume_mm3']) < max(.01, abs(p['volume']) * 1e-6), p['name']
    step_sha = sha(step)
    with step.open('rb') as src, gzip.open(str(step) + '.gz', 'wb', compresslevel=6) as dst:
        shutil.copyfileobj(src, dst)
    step.unlink()
    index = {'revision': 'R36J-ARRIVAL-CANDIDATE-20261106', 'manufacturing_release': False,
             'physical_fit_pass': False, 'source_step_sha256': step_sha, 'parent_step_sha256': BASE_SHA,
             'pi_representation': 'Pi5 design references on all3 modules for envelope review only; not an ownership/allocation statement. Both Pi4/Pi5 were checked against modified prints.',
             'unchanged_parts_qualified': False, 'parts': meta, 'removed_baseline_parts': removed,
             'modified_printed_parts': sorted(modified_prints),
             'limitations': ['Original A076-B clamp shape/wheel thickness, B0176 actual revision/holes, KS0170 real envelope and BX100 remain unqualified.',
                             'UBEC remains a provisional baseline reference; no actual unit bought.',
                             'No strength, print tolerance, continuous motion, cooling, wiring, power or running test completed.']}
    (OUT / 'model-index.json').write_text(json.dumps(index, indent=2) + '\n')
    report['candidate_step_sha256'] = step_sha
    report['step_roundtrip'] = {'parts': len(readback), 'all_valid': True, 'all_bounds_match': True,
                               'solid_volumes_match': True, 'surface_volumes_not_used': True}
    (OUT / 'combined-verification.json').write_text(json.dumps(report, indent=2) + '\n')
    assert sha(Path(__file__)) == generator_sha, 'Generator changed during execution'
    files = sorted(p for p in OUT.rglob('*') if p.is_file() and p.name != 'manifest.json')
    (OUT / 'manifest.json').write_text(json.dumps({'manufacturing_release': False, 'files': [
        {'file': p.relative_to(OUT).as_posix(), 'sha256': sha(p)} for p in files]}, indent=2) + '\n')
    print(json.dumps({'changed_prints': len(modified_prints), 'all_prints': len(print_rows), 'assembly_parts': len(shapes), 'nominal_checks_pass': True, 'manufacturing_release': False}), flush=True)


if __name__ == '__main__':
    main()
