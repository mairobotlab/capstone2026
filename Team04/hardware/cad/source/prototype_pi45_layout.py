"""Pi4/Pi5 common-upper reference layouts and explicit cable-space candidates.

This produces alternative named reference assemblies, not manufactured-component
CAD or a release of printed parts. Existing printed upper bases are checked but
never changed. All non-dimensioned geometry is labelled as a design allowance.
"""
from pathlib import Path
import hashlib
import json
import math
import cadlib as B
from support_free import read
from step_io import read_parts
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

CAD = Path(__file__).resolve().parents[1]
OUT = CAD / 'prototypes/pi45-common-layout'
EVIDENCE = CAD.parent / 'parts/research/20261106/pi-mixed'
INDEX_SHA = '0a4fa541e46027846d09c2a4c90ccb7bc0a37d77fa84ddc7f54ba20f41d7dcb2'
STEP_SHA = 'a981a0133f095adbbbda7b63b49c813b758cbc05c84323756cb8e1839a5234f7'
MODULES = {'HEAD': 0, 'CHEST': 150, 'ABDOMEN': 300}
OLD_RESERVES = ['Pi_USB_PLUG_ACCESS', 'Pi_USBC_BEND', 'CSI_ROUTE', 'CSI_RISE']
COMMON_BOXES = {
    'USB_SELECTED_PLUG_SPACE': (8, 31.8, 57.9, 98, 76, 98),
    'USBC_PLUG_SPACE': (101.8, 119.3, 98.2, 121.2, 74, 88),
    'CSI_CROSSBOARD_SPACE': (30, 78, 74, 94, 99, 101.5),
    'CSI_CAMERA_TRUNK_SPACE': (22, 38, 24, 84, 99, 101.5),
    'CSI_CAMERA_DROP_SPACE': (28.5, 31.5, 24, 44, 77.2, 100.5),
    'CSI_CAMERA_EXIT_SPACE': (26.8, 31.5, 24, 44, 75.5, 77.2),
}
PI5_BOXES = {
    'USB_CAMERA_SIDE_REF': (32, 54, 40.4, 57.6, 75.6, 93.6),
    'USB_SELECTED_STACK_REF': (32, 54, 58.3, 75.5, 75.6, 93.6),
    'ETHERNET_REF': (32, 54, 76.8, 94.8, 75.6, 91.6),
    'USBC_REF': (103.55, 114.05, 88, 99, 75.6, 80.1),
    'HDMI0_REF': (90.2, 98.2, 90, 99, 75.6, 80.1),
    'HDMI1_REF': (76.8, 84.8, 90, 99, 75.6, 80.1),
    # These rounded integer regions cover the two visible camera connector sites
    # in the reference drawing; their outlines are not manufacturing dimensions.
    'CAM_CONNECTOR_REGION': (63, 73, 79, 96, 75.6, 80.1),
    'CSI_BOARD_RISE_SPACE': (62, 73, 79, 96, 75.6, 100.5),
    # Budget based on the official 63.5x42.5x13.7 overall drawing, enlarged to
    # 65x44x20 above the PCB. The exact component pose/outline is not supplied.
    'ACTIVE_COOLER_DESIGN_BUDGET': (55, 120, 47, 91, 75.6, 95.6),
}
PI4_BOXES = {
    'CAM_CONNECTOR_REGION': (70, 78, 72, 96, 75.6, 81.1),
    'CSI_BOARD_RISE_SPACE': (70, 78, 72, 96, 75.6, 100.5),
}
BLOCKED_USB = (8, 31.8, 40, 58, 76, 98)
EPS = 1e-3


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def overlap(a, b, margin=0):
    return all(min(a[i + 3], b[i + 3]) - max(a[i], b[i]) > -margin for i in range(3))


def cv(a, b):
    v = B.common_volume(a, b)
    assert v is not None
    return max(0.0, v)


def gap(a, b):
    q = BRepExtrema_DistShapeShape(a, b)
    q.Perform()
    assert q.IsDone()
    return q.Value()


def build_variant(variant, module, offset, load):
    """Return shapes and per-part provenance; all coordinates match R36J."""
    shapes, meta = {}, {}

    def add(tail, shape, kind, note, source=None):
        name = f'{module}_{variant}_{tail}'
        shapes[name] = shape
        meta[name] = {'module': module, 'kind': kind, 'role': 'pi_common_layout',
                      'note': note, 'source': source, 'bounds_mm': B.bounds(shape),
                      'volume_mm3': B.volume(shape), 'valid': bool(BRepCheck_Analyzer(shape).IsValid()),
                      'physical_geometry_qualified': False}
        assert meta[name]['valid']

    pcb = load(module + '_Pi4_PCB_REF')
    if variant == 'Pi5':
        for x, y in [(58.5 + offset, 49.5), (116.5 + offset, 86.5)]:
            pcb = B.cut(pcb, B.cylz(x, y, 73, 1.5, 4))
    add('PCB_REF', pcb, 'REFERENCE',
        'Common 85x56 outline and 58x49 main-hole pattern; inherited thickness1.6 is an allowance. Pi5 additionally has the two dimensioned Ø3 cooler holes.',
        'pi5-mechanical-current.pdf' if variant == 'Pi5' else 'pi4-mechanical.pdf')
    if variant == 'Pi4':
        for tail in ['USB_STACKS_REF', 'ETHERNET_REF', 'GPIO_REF', 'POWER_HDMI_REF']:
            add(tail, load(module + '_Pi4_' + tail), 'REFERENCE',
                'Existing R36J Pi4 connector envelope, retained; not an exact component CAD model.', 'pi4-mechanical.pdf')
    else:
        add('GPIO_REF', load(module + '_Pi4_GPIO_REF'), 'DESIGN_ALLOWANCE',
            'Existing broad GPIO envelope reused as a provisional space budget; not a Pi5 component drawing.', 'pi5-mechanical-current.pdf')
    regions = dict(COMMON_BOXES)
    regions.update(PI5_BOXES if variant == 'Pi5' else PI4_BOXES)
    for tail, dims in regions.items():
        shape = B.box(dims[0] + offset, dims[1] + offset, *dims[2:])
        kind = 'RESERVE' if 'SPACE' in tail or 'BUDGET' in tail else 'DESIGN_ALLOWANCE'
        note = ('Explicit design allowance; dimensions not supplied by a purchased cable/connector SKU. '
                'For checking external installation space, not complete electronics geometry.')
        if tail == 'ACTIVE_COOLER_DESIGN_BUDGET':
            note = ('Official Active Cooler selected only as a design reference, NOT claimed owned. '
                    'Official overall dimensions63.5x42.5x13.7 include clips; this65x44x20 top budget is enlarged and approximately placed. '
                    'Internal intersections with camera-rise/GPIO/mount hardware are bounding-envelope overlaps, not proof of physical collision or fit.')
        add(tail, shape, kind, note, 'active-cooler-mechanical.pdf' if 'COOLER' in tail else None)
    if variant == 'Pi5':
        for i, (x, y) in enumerate([(58.5, 49.5), (116.5, 86.5)], 1):
            add(f'COOLER_CLIP_SPACE_{i}', B.cylz(x + offset, y, 70, 3, 4), 'RESERVE',
                'Under-board clip budget Ø6 x4 below PCB; centre from official Ø3 cooler hole. Diameter/depth are design allowances, not measured clip dimensions.',
                'pi5-mechanical-current.pdf')
    return shapes, meta


def main():
    generator_sha = sha(Path(__file__))
    assert sha(CAD / 'model-index.json') == INDEX_SHA
    assert sha(CAD / 'MASCOT.step') == STEP_SHA
    model = json.loads((CAD / 'model-index.json').read_text())
    assert model['revision'] == 'R36J'
    OUT.mkdir(parents=True, exist_ok=True)
    loaded, hashes = {}, {}

    def load(name):
        if name not in loaded:
            p = CAD / 'cache' / (name + '.brep')
            hashes[name] = sha(p)
            s = read(name)
            assert BRepCheck_Analyzer(s).IsValid()
            q = model['parts'][name]
            assert max(abs(a - b) for a, b in zip(B.bounds(s), q['bounds_mm'])) < 1e-5
            assert abs(B.volume(s) - q['volume_mm3']) < max(.001, abs(q['volume_mm3']) * 1e-6)
            loaded[name] = s
        return loaded[name]

    report = {'manufacturing_release': False, 'physical_fit_pass': False,
              'upper_shape_changed': False, 'upper_change_reason': 'No external collision requiring a printed upper cut was found for the selected connector/layout allowances.',
              'source_step_sha256': STEP_SHA, 'source_index_sha256': INDEX_SHA,
              'generator_sha256': generator_sha, 'variants': {}, 'blocked_USB_example': {},
              'qualification_scope': 'Static external context only. Reference envelopes, cable corridors and cooler budgets do not certify complete electronics, FFC bending, cooling or running performance.'}
    index, exports = {}, {}
    for variant in ['Pi4', 'Pi5']:
        variant_shapes, variant_meta, variant_checks = {}, {}, {}
        for mod, offset in MODULES.items():
            shapes, meta = build_variant(variant, mod, offset, load)
            variant_shapes.update(shapes)
            variant_meta.update(meta)
            replaced = [n for n, q in model['parts'].items() if q['module'] == mod and q['role'] in ['pi4', 'pi4_connector']]
            replaced += [mod + '_' + s for s in OLD_RESERVES]
            own_fasteners = [n for n, q in model['parts'].items() if q['module'] == mod and q['role'] == 'pi_fastener']
            context = {n: q for n, q in model['parts'].items()
                       if q['module'] == mod and n not in replaced and n not in own_fasteners}
            result = {'replaced_baseline_parts': replaced,
                      'own_mount_fasteners_checked_separately': own_fasteners,
                      'external_context_includes_other_reserves': True,
                      'external_checks': {}, 'own_mount_intersections': [], 'reference_internal_intersections': []}
            for name, s in shapes.items():
                bb = B.bounds(s)
                row = {'intersections': [], 'intersection_tested': [], 'bounds_separated': [], 'nearby_distances': []}
                for other, q in context.items():
                    if overlap(bb, q['bounds_mm']):
                        v = cv(s, load(other))
                        row['intersection_tested'].append(other)
                        if v > EPS:
                            row['intersections'].append({'part': other, 'kind': q['kind'], 'volume_mm3': v})
                    else:
                        row['bounds_separated'].append(other)
                    # Distances to the actual upper base are recorded for clip and board budgets.
                    if other == mod + '_upper_base' and ('CLIP' in name or name.endswith('PCB_REF')):
                        row['nearby_distances'].append({'part': other, 'distance_mm': gap(s, load(other))})
                assert not row['intersections'], (variant, name, row['intersections'])
                result['external_checks'][name] = row
                for fastener in own_fasteners:
                    if overlap(bb, model['parts'][fastener]['bounds_mm']):
                        v = cv(s, load(fastener))
                        if v > EPS:
                            result['own_mount_intersections'].append({'part': name, 'fastener': fastener, 'volume_mm3': v,
                                'interpretation': 'Budget overlap requires detailed local reconciliation; does not justify a printed cut on its own.'})
            names = list(shapes)
            for i, name in enumerate(names):
                for other in names[i + 1:]:
                    if overlap(meta[name]['bounds_mm'], meta[other]['bounds_mm']):
                        v = cv(shapes[name], shapes[other])
                        if v > EPS:
                            result['reference_internal_intersections'].append({'parts': [name, other], 'volume_mm3': v,
                                'interpretation': 'Separate component allowances/corridors can overlap at connections or inside broad budgets; not a physical-fit pass.'})
            variant_checks[mod] = result
            if variant == 'Pi5':
                blocked = B.box(BLOCKED_USB[0] + offset, BLOCKED_USB[1] + offset, *BLOCKED_USB[2:])
                hits = []
                for other, q in context.items():
                    if overlap(B.bounds(blocked), q['bounds_mm']):
                        v = cv(blocked, load(other))
                        if v > EPS:
                            hits.append({'part': other, 'kind': q['kind'], 'volume_mm3': v})
                assert any(x['part'] == mod + '_upper_base' for x in hits)
                report['blocked_USB_example'][mod] = {'slot_centre_local_y_mm': 49,
                    'plug_design_allowance_bounds_mm': B.bounds(blocked), 'intersections': hits,
                    'selected_resolution': 'Use Pi5 stack at local y66.9 for C1 USB. No camera-bracket cut. A different/right-angle plug needs its own verified envelope.'}
        index[variant] = variant_meta
        report['variants'][variant] = variant_checks
        exports[variant] = variant_shapes
    assert sha(Path(__file__)) == generator_sha, 'Generator changed during run'
    for variant, shapes in exports.items():
        f = OUT / f'{variant}_ALL_MODULES_REFERENCE.step'
        B.export_step(f, shapes, variant + ' common-upper reference layout NOT manufacturing CAD')
        back = read_parts(f)
        assert len(back) == len(shapes) and all(q['valid'] for q in back)
        report.setdefault('step_roundtrip', {})[variant] = {'parts': len(back), 'all_valid': True,
            'volume_delta_mm3': abs(sum(x['volume'] for x in back) - sum(B.volume(x) for x in shapes.values()))}
    inputs = {'source_step_sha256': STEP_SHA, 'source_index_sha256': INDEX_SHA,
        'generator_sha256': generator_sha, 'consumed_cache_sha256': hashes,
        'primary_source_files': json.loads((EVIDENCE / 'sources.json').read_text())['files'],
        'board_transform': 'module X=offset+120-u, Y=96-v; bottom Z74, allowance thickness1.6',
        'dimensioned_facts_mm': {'board_xy': [85, 56], 'main_hole_pitch': [58, 49], 'main_hole_diameter': 2.7,
            'Pi5_USB_centres_v': [29.1, 47], 'Pi5_Ethernet_centre_v': 10.2,
            'Pi4_USBC_centre_u': 7.7, 'Pi5_USBC_centre_u': 11.2,
            'Pi5_HDMI_centres_u': [25.8, 39.2], 'Pi5_cooler_holes_uv': [[3.5, 9.5], [61.5, 46.5]],
            'official_active_cooler_overall': [63.5, 42.5, 13.7]},
        'common_design_allowance_boxes_xxyyzz_mm': COMMON_BOXES,
        'Pi5_design_allowance_boxes_xxyyzz_mm': PI5_BOXES,
        'Pi4_design_allowance_boxes_xxyyzz_mm': PI4_BOXES,
        'unqualified': ['PCB thickness', 'connector widths/depths/heights not dimensioned in source', 'actual plug body and bend radius',
            'selected cooler exact pose, local cut-outs and clips', 'owned cooler identity', 'FFC centreline/folds/length',
            'board underside components', 'dynamic interference', 'thermal and electrical performance'],
        'manufacturing_release': False, 'printed_part_exports': [],
        'decision': 'Preserve all three existing upper shapes for Pi compatibility; change references and cable-space choices. Other joint/motor/C1 changes are managed separately.'}
    (OUT / 'design-inputs.json').write_text(json.dumps(inputs, ensure_ascii=False, indent=2) + '\n')
    (OUT / 'layout-index.json').write_text(json.dumps(index, ensure_ascii=False, indent=2) + '\n')
    (OUT / 'verification.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    manifest = {'manufacturing_release': False, 'files': [
        {'file': p.name, 'sha256': sha(p)} for p in sorted(OUT.iterdir()) if p.suffix in ['.step', '.json'] and p.name != 'manifest.json']}
    (OUT / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    assert sha(CAD / 'model-index.json') == INDEX_SHA and sha(CAD / 'MASCOT.step') == STEP_SHA
    assert all(sha(CAD / 'cache' / (name + '.brep')) == digest for name, digest in hashes.items())
    assert sha(Path(__file__)) == generator_sha
    print(json.dumps({'output': str(OUT), 'upper_shape_changed': False,
        'step_roundtrip': report['step_roundtrip'], 'external_context_collisions': 0,
        'known_blocked_USB_cases': len(report['blocked_USB_example']), 'manufacturing_release': False}, indent=2))


if __name__ == '__main__':
    main()
