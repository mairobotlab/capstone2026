"""Isolated camera tape-spacing candidate; never changes the integrated candidate.

Four inherited mounting lands are recessed by the nominal, uncompressed EVA
thickness. Existing camera pose, backing plate, central window and FFC exit stay
unchanged. This is a geometric spacing experiment, not adhesive qualification.
"""
from pathlib import Path
import hashlib
import json
import math
import numpy as np

import cadlib as B
from support_free import read, unify
from build_arrival_candidate import load_brep
from prototype_mf_column_joint import write_stl
from prototype_pi45_layout import build_variant, gap
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepTools import BRepTools

CAD = Path(__file__).resolve().parents[1]
OUT = CAD / 'prototypes/camera-tape-mount'
ARRIVAL = CAD / 'prototypes/arrival-fit-candidate'
BASE_SHA = 'a981a0133f095adbbbda7b63b49c813b758cbc05c84323756cb8e1839a5234f7'
ARRIVAL_SHA = 'd3d4154abb01fe05ee852e191a2fef83c608b6d9613e0a5d48fcaf763e18a6cf'
BASE_INDEX_SHA = '0a4fa541e46027846d09c2a4c90ccb7bc0a37d77fa84ddc7f54ba20f41d7dcb2'
ARRIVAL_INDEX_SHA = '91ede71fe9521a4c843d312ddea3fc5f481665b3cf9794f74bfa9de27f2b001e'
ROOF_SHA = {
    'HEAD': 'a68d7ed7ebf23f138bd3d9fe14ef6c16279950f994c19562ac3502fdb1d75b2c',
    'CHEST': '89a94de9532561e8d85d9fcff73d0aa14ec06303d4b2814e623747049f0b8313',
    'ABDOMEN': '75ef7f3d22d7fdb16941d605a4a07f72bd0fc30f222b016c0775916f89e10a5b',
}
MODULES = {'HEAD': 0, 'CHEST': 150, 'ABDOMEN': 300}
PIVOT = (8, 34, 80)
ANGLE = -17.0
PCB_BACK = 19.66711884
TAPE_NOMINAL = 1.0
LAND_RADIUS = 2.2
LAND_CENTRES = [(y, z) for y in (23.5, 44.5) for z in (77.0, 89.5)]
EPS = 1e-3


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def cv(a, b):
    v = B.common_volume(a, b)
    assert v is not None
    return max(0.0, v)


def placed(shape, offset=0):
    return B.move(B.rot(shape, PIVOT, (0, 1, 0), ANGLE), dx=offset)


def overlap(a, b, margin=0):
    return all(min(a[k + 3], b[k + 3]) - max(a[k], b[k]) > -margin for k in range(3))


def modify_roof(original, offset=0):
    """Return roof and four nominal tape patches, all in assembly coordinates.

    The removed solid itself supplies each tape patch: no new occupied space is
    introduced. Lateral clip protects the existing vertical support posts.
    Annular holes remain; their exact physical PCB match is no longer required
    for bolts, and no invented extra adhesive area is credited to their centres.
    """
    roof, tapes, cuts = original, {}, {}
    clip = B.box(PCB_BACK - .01, PCB_BACK + TAPE_NOMINAL,
                 21.5, 46.5, 74.5, 92.5)
    for i, (y, z) in enumerate(LAND_CENTRES, 1):
        cutter = placed(B.common(B.cylx(PCB_BACK - .01, y, z, LAND_RADIUS,
                                       TAPE_NOMINAL + .01), clip), offset)
        tape = B.common(original, cutter)
        assert B.n_solids(tape) == 1 and B.volume(tape) > 5
        tapes[str(i)] = unify(tape)
        cuts[str(i)] = cutter
        roof = B.cut(roof, cutter)
    roof = unify(roof)
    assert B.n_solids(roof) == 1 and BRepCheck_Analyzer(roof).IsValid()
    return roof, tapes, cuts


def main():
    generator_sha = sha(Path(__file__))
    helper_path = CAD / 'source/prototype_mf_column_joint.py'
    helper_sha = sha(helper_path)
    assert sha(CAD / 'MASCOT.step') == BASE_SHA
    assert sha(CAD / 'model-index.json') == BASE_INDEX_SHA
    assert sha(ARRIVAL / 'model-index.json') == ARRIVAL_INDEX_SHA
    base = json.loads((CAD / 'model-index.json').read_text())
    current = json.loads((ARRIVAL / 'model-index.json').read_text())
    assert current['source_step_sha256'] == ARRIVAL_SHA
    OUT.mkdir(parents=True, exist_ok=True)
    for directory in ['brep', 'stl']:
        (OUT / directory).mkdir(exist_ok=True)
    loaded, hashes = {}, {}

    def load(name):
        if name not in loaded:
            path = CAD / 'cache' / (name + '.brep')
            hashes[str(path.relative_to(CAD))] = sha(path)
            loaded[name] = read(name)
            assert BRepCheck_Analyzer(loaded[name]).IsValid()
            assert np.allclose(B.bounds(loaded[name]), base['parts'][name]['bounds_mm'], atol=1e-6)
        return loaded[name]

    report = {'physical_fit_pass': False, 'adhesive_retention_qualified': False,
              'camera_optical_pose_preserved_nominal_only': True,
              'camera_datum_mm': list(PIVOT), 'camera_down_deg': 17,
              'nominal_uncompressed_EVA_thickness_mm': TAPE_NOMINAL,
              'modules': {}, 'stl': {}}
    replacements, print_files, refs, review_shapes, removed = {}, {}, {}, {}, []
    roofs = {}
    for module, offset in MODULES.items():
        print('Camera tape candidate', module, flush=True)
        name = module + '_upper_base'
        source = ARRIVAL / 'changed-brep' / (name + '.brep')
        assert sha(source) == ROOF_SHA[module]
        original = load_brep(source)
        roof, tapes, cutters = modify_roof(original, offset)
        roofs[module] = roof
        added = B.volume(B.cut(roof, original))
        removed_shape = B.cut(original, roof)
        tape_union = B.fuse(*list(tapes.values()))
        reconstruction_error = B.volume(B.cut(removed_shape, tape_union)) + B.volume(B.cut(tape_union, removed_shape))
        assert added < EPS and reconstruction_error < EPS
        camera_names = [n for n, q in base['parts'].items()
                        if q['module'] == module and q['role'] == 'camera']
        hardware = [n for n, q in base['parts'].items()
                    if q['module'] == module and q['role'] == 'camera_fastener']
        assert len(camera_names) == 3 and len(hardware) == 8
        removed.extend(hardware)
        pcb = load(module + '_B0176_PCB')
        lens = load(module + '_B0176_lens_layout')
        ffc = load(module + '_B0176_FFC_layout')
        review_shapes[name] = roof
        for n in camera_names:
            review_shapes[n] = load(n)
        # Audit the entire camera local context, all modelled physical categories
        # and RESERVE shapes, except deliberately removed camera hardware. Source
        # unchanged candidates use the hash-bound baseline; newer Pi reserves are
        # independently generated for both variants below.
        tape_rows, context_hits, checked_names = [], [], set()
        tape_box = B.bounds(tape_union)
        local_context = {}
        for n, q in base['parts'].items():
            if q['module'] != module or n == name or n in hardware:
                continue
            if overlap(tape_box, q['bounds_mm'], 3):
                local_context[n] = load(n)
        for i, tape in tapes.items():
            untilted = B.rot(B.move(tape, dx=-offset), PIVOT, (0, 1, 0), -ANGLE)
            b = B.bounds(untilted)
            assert abs(b[0] - PCB_BACK) < 1e-6 and abs(b[3] - PCB_BACK - TAPE_NOMINAL) < 1e-6
            assert cv(tape, roof) < EPS and cv(tape, pcb) < EPS
            row = {'patch': i, 'bounds_camera_frame_mm': b,
                   'nominal_tape_volume_mm3': B.volume(tape),
                   'geometric_bond_land_area_mm2': B.volume(tape) / TAPE_NOMINAL,
                   'PCB_distance_mm': gap(tape, pcb), 'support_distance_mm': gap(tape, roof),
                   'lens_distance_mm': gap(tape, lens), 'FFC_distance_mm': gap(tape, ffc)}
            assert row['PCB_distance_mm'] < 1e-6 and row['support_distance_mm'] < 1e-6
            assert row['lens_distance_mm'] > 0 and row['FFC_distance_mm'] > 0
            for n, other in local_context.items():
                checked_names.add(n)
                v = cv(tape, other)
                if v > EPS:
                    context_hits.append({'patch': i, 'part': n, 'volume_mm3': v})
            ref_name = f'{module}_CAMERA_EVA1mm_NOMINAL_PATCH_{i}'
            ref_file = OUT / 'brep' / (ref_name + '.brep')
            BRepTools.Write_s(tape, str(ref_file))
            refs[ref_name] = {'file': str(ref_file.relative_to(OUT)), 'module': module,
                             'kind': 'DESIGN_ALLOWANCE', 'role': 'camera_tape',
                             'note': 'Nominal uncompressed EVA1mm at inherited annular PCB lands. Actual bare-board area, adhesive and compression NOT qualified.'}
            review_shapes[ref_name] = tape
            tape_rows.append(row)
        assert not context_hits, context_hits
        pi_checks = {}
        for variant in ['Pi4', 'Pi5']:
            ss, mm = build_variant(variant, module, offset, load)
            hits = []
            for n, shape in ss.items():
                if overlap(tape_box, B.bounds(shape)):
                    v = cv(tape_union, shape)
                    if v > EPS:
                        hits.append({'part': n, 'volume_mm3': v})
            assert not hits
            pi_checks[variant] = {'all_reference_names': sorted(ss), 'intersections': hits}
        report['modules'][module] = {
            'input_upper_brep_sha256': ROOF_SHA[module], 'brep_valid': True, 'solids': 1,
            'new_hard_material_mm3': added, 'removed_material_mm3': B.volume(removed_shape),
            'removed_material_equals_nominal_tape_symmetric_difference_mm3': reconstruction_error,
            'patches': tape_rows,
            'total_geometric_land_area_mm2': sum(r['geometric_bond_land_area_mm2'] for r in tape_rows),
            'unchanged_camera_reference_names': camera_names,
            'removed_camera_hardware': hardware,
            'local_context_checked': sorted(checked_names), 'context_intersections': context_hits,
            'Pi_variant_tape_checks': pi_checks,
            'scope': 'Hard roof only loses material; nominal tape occupies exactly previously occupied support material. Camera bodies stay byte-source-identical and rigid pose unchanged. Existing full roof audits therefore remain applicable outside this local cut. Real PCB components/FFC deformation/adhesive strength are not modelled.',
        }
        brep = OUT / 'brep' / (name + '.brep')
        BRepTools.Write_s(roof, str(brep))
        replacements[name] = str(brep.relative_to(OUT))
        print_shape = B.move(roof, dx=-offset, dz=-64)
        stl = OUT / 'stl' / (name + '.stl')
        report['stl'][name] = write_stl(print_shape, stl)
        print_files[name] = str(stl.relative_to(OUT))

    # Geometrically prove that the local conversion is identical on all modules.
    local_tapes = [B.move(review_shapes[f'{m}_CAMERA_EVA1mm_NOMINAL_PATCH_{i}'], dx=-off)
                   for m, off in MODULES.items() for i in ['1', '2', '3', '4']]
    for k in range(4):
        for j in [1, 2]:
            a, b = local_tapes[k], local_tapes[4 * j + k]
            assert B.volume(B.cut(a, b)) + B.volume(B.cut(b, a)) < EPS
    report['all_modules_same_local_patch_geometry'] = True
    design = {'source_step_sha256': BASE_SHA, 'source_index_sha256': BASE_INDEX_SHA,
              'parent_arrival_step_sha256': ARRIVAL_SHA, 'parent_arrival_index_sha256': ARRIVAL_INDEX_SHA,
              'generator_sha256': generator_sha, 'STL_helper_file': str(helper_path.relative_to(CAD)),
              'STL_helper_sha256': helper_sha, 'source_upper_brep_sha256': ROOF_SHA,
              'source_cache_sha256': hashes, 'units': 'mm',
              'selected_user_condition': 'B0176 fixed by purchased nominal1mm EVA tape; camera mounting screws not required.',
              'camera_local_frame': {'unrotate_deg': 17, 'pivot': list(PIVOT), 'PCB_back_normal_coordinate': PCB_BACK,
                                     'land_centres_yz': LAND_CENTRES, 'inherited_land_radius': LAND_RADIUS,
                                     'new_support_plane_normal_coordinate': PCB_BACK + TAPE_NOMINAL},
              'physical_values_not_known': ['EVA compression and adhesive properties', 'Actual bare PCB land area and rear component locations',
                                            'Actual board revision/outline', 'FFC restoring force', 'Vibration/temperature retention'],
              'manufacturing_release': False, 'physical_fit_pass': False}
    patch = {'parent_arrival_step_sha256': ARRIVAL_SHA, 'replacements': replacements,
             'print_files': print_files, 'removed_parts': removed, 'added_parts': refs,
             'replacement_metadata': {n: {'note': 'MF-column candidate roof plus four camera support lands recessed1mm for nominal EVA tape. Original17deg camera pose and central/FFC openings retained. No camera mounting bolts. Adhesive and actual PCB land qualification pending.',
                                          'physical_fit_qualified': False} for n in replacements}}
    for name, data in [('design-inputs.json', design), ('verification.json', report), ('replacements.json', patch)]:
        (OUT / name).write_text(json.dumps(data, indent=2, ensure_ascii=False) + '\n')
    B.export_step(OUT / 'CAMERA_TAPE_CANDIDATE.step', review_shapes, 'MASCOT nominal EVA1mm camera spacing candidate')
    assert sha(Path(__file__)) == generator_sha and sha(helper_path) == helper_sha
    for module in MODULES:
        assert sha(ARRIVAL / 'changed-brep' / (module + '_upper_base.brep')) == ROOF_SHA[module]
    files = [{'file': str(p.relative_to(OUT)), 'sha256': sha(p)} for p in sorted(OUT.rglob('*'))
             if p.is_file() and p.name not in ['manifest.json', 'README.md']]
    (OUT / 'manifest.json').write_text(json.dumps({'generator_sha256': generator_sha,
        'physical_fit_pass': False, 'manufacturing_release': False, 'files': files}, indent=2) + '\n')
    print(json.dumps({'changed_upper_bases': 3, 'removed_camera_fastener_refs': len(removed),
                      'nominal_tape_refs': len(refs), 'output': str(OUT), 'physical_fit_pass': False}), flush=True)


if __name__ == '__main__':
    main()
