"""Isolated, assembly-simplifying gate experiment; no production files changed.

Unite the existing flap and hinge and restore only the four disused joint
holes. Servo, journal, stop and tool interfaces remain inherited. This removes
eight countersunk bolts and eight thin nuts across H/A. Support-free printing
is deliberately NOT claimed for the united part.
"""
from pathlib import Path
import hashlib
import json
import math

import cadlib as B
from support_free import unify
from build_arrival_candidate import load_brep
from prototype_mf_column_joint import write_stl
from step_io import read_parts
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepTools import BRepTools

CAD = Path(__file__).resolve().parents[1]
OUT = CAD / 'prototypes/easy-servo-joints'
LATEST = CAD / 'prototypes/arrival-fit-tape-camera'
ARRIVAL = CAD / 'prototypes/arrival-fit-candidate'
BASE_SHA = 'a981a0133f095adbbbda7b63b49c813b758cbc05c84323756cb8e1839a5234f7'
EPS = 1e-3


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def cv(a, b):
    v = B.common_volume(a, b)
    assert v is not None, 'Boolean failure must not pass'
    return max(0., v)


def overlaps(a, b):
    return all(min(a[k+3], b[k+3]) >= max(a[k], b[k]) - 1e-5 for k in range(3))


def swept_bounds(ax, sign, y0, y1):
    """Continuous outer bound for all restore boxes over outward 0..90 deg.

    H: dx in [-1.5,6.5], dz in [-19.4,-4.6]; x'=dx*cos+dz*sin,
    z'=-dx*sin+dz*cos. A is its x reflection with opposite rotation.
    Extrema include the interval interior; this is not angle sampling.
    """
    reach = math.hypot(1.5, 19.4)
    return [ax-reach if sign == 1 else ax-6.5, y0,
            60-math.hypot(6.5, 19.4),
            ax+6.5 if sign == 1 else ax+reach, y1, 61.5]


def main():
    inputs = [Path(__file__), CAD/'source/cadlib.py', CAD/'source/support_free.py',
              CAD/'source/prototype_mf_column_joint.py',
              CAD/'MASCOT.step', CAD/'model-index.json',
              LATEST/'model-index.json', LATEST/'manifest.json',
              ARRIVAL/'model-index.json', ARRIVAL/'manifest.json', ARRIVAL/'combined-verification.json',
              ARRIVAL/'baseline-cache-provenance.json']
    hashes = {str(p.relative_to(CAD)): sha(p) for p in inputs}
    assert hashes['MASCOT.step'] == BASE_SHA
    latest = json.loads((LATEST/'model-index.json').read_text())
    context = json.loads((ARRIVAL/'model-index.json').read_text())
    provenance = json.loads((ARRIVAL/'baseline-cache-provenance.json').read_text())
    for folder, required in [(LATEST, ['model-index.json']),
                             (ARRIVAL, ['model-index.json','combined-verification.json'])]:
        listed = {r['file']:r['sha256'] for r in json.loads((folder/'manifest.json').read_text())['files']}
        for name in required:
            assert sha(folder/name) == listed[name], (folder,name)
    combined = json.loads((ARRIVAL/'combined-verification.json').read_text())
    assert combined['candidate_step_sha256'] == context['source_step_sha256']
    assert combined['baseline_cache_sha256'] == provenance['cache_sha256_before']
    assert provenance['status'] == 'EXACT_MASTER_IMPORT_CACHE_MATCH'
    assert provenance['cache_sha256_before'] == provenance['cache_sha256_after']
    # Latest print bounds override the earlier full-assembly print bounds.
    meta = {**context['parts'], **latest['parts']}
    OUT.mkdir(parents=True, exist_ok=True)
    for directory in ('brep', 'stl'):
        (OUT/directory).mkdir(exist_ok=True)

    report = {'manufacturing_release': False, 'physical_fit_pass': False,
              'structural_strength_qualified': False, 'support_free_print': False,
              'source_print_step_sha256': latest['source_step_sha256'],
              'source_full_assembly_step_sha256': context['source_step_sha256'],
              'scope': 'Only new gate joint-fill material, nominal static/motion space, '
                       'and retained gate tool passages; not full servo qualification.',
              'modules': {}, 'source_files_sha256': hashes}
    patch = {'replacements': {}, 'removed_parts': [], 'added_parts': {},
             'print_files': {}, 'manufacturing_release': False}
    finished = {}
    for mod, ax, sign in [('HEAD', 36.5, 1), ('ABDOMEN', 435., -1)]:
        print('Building', mod, flush=True)
        oldnames = [mod+'_gate_flap', mod+'_gate_hinge']
        source = []
        for name in oldnames:
            path = CAD/'cache'/(name+'.brep')
            digest = sha(path)
            assert digest == provenance['cache_sha256_before'][name]
            hashes[str(path.relative_to(CAD))] = digest
            shape = load_brep(path)
            assert max(abs(a-b) for a,b in zip(B.bounds(shape), meta[name]['bounds_mm'])) < 1e-5
            assert abs(B.volume(shape)-meta[name]['volume_mm3']) < .001
            source.append(shape)
        old = B.fuse(*source)
        # Restoring rectangles are completely inside each unperforated side web.
        # They cover each old Ø3.2 bore, Ø6.72 countersink and AF5.7 nut pocket.
        x0, x1 = sorted((ax-sign*1.5, ax+sign*6.5))
        fills = [B.box(x0, x1, y-3.4, y+3.4, z-3.4, z+3.4)
                 for y in (-35.5, 35.5) for z in (44., 52.)]
        new = unify(B.fuse(old, *fills))
        assert BRepCheck_Analyzer(new).IsValid() and B.n_solids(new) == 1
        assert abs(B.volume(old)-cv(new, old)) < EPS
        assert max(abs(a-b) for a,b in zip(B.bounds(old), B.bounds(new))) < 1e-5
        delta = B.cut(new, old)
        restored = B.fuse(*fills)
        assert abs(B.volume(delta)-cv(delta, restored)) < EPS
        assert 300 < B.volume(delta) < 1000
        removed_hardware = [n for n in context['parts'] if n.startswith(mod+'_gate_joint_')]
        assert len(removed_hardware) == 8
        excluded = set(oldnames + removed_hardware)
        sweeps = []
        for y0, y1 in ((-38.9,-32.1),(32.1,38.9)):
            box = swept_bounds(ax, sign, y0, y1)
            candidates = [n for n,q in meta.items()
                          if n not in excluded and overlaps(box,q['bounds_mm'])]
            # All remaining solid, supplier and cable-space bounding boxes must be
            # disjoint: if even one overlaps, require a new explicit CAD check.
            assert not candidates, (mod, box, candidates)
            sweeps.append({'bounds_mm': box, 'overlapping_other_part_bounds': candidates,
                           'all_context_parts_considered': len(meta)-len(excluded),
                           'continuous_degrees': [0, 90*sign]})
        tools = []
        tool_shapes = {'OEM_centre_long_driver_capacity_D5_2':
                       B.cyly(ax, -70, 60, 2.6, 140)}
        for offset in (-8,8):
            tool_shapes['M3_horn_head_passage_'+str(offset)] = B.cyly(ax+offset,-70,60,3.04,117)
        for label, tool in tool_shapes.items():
            # Strictly prove that the alteration does not narrow a legacy path.
            # Full legacy passage accessibility remains source dependent.
            v = cv(delta,tool)
            assert v < EPS
            tools.append({'passage':label,'added_material_intersection_mm3':v,
                          'unchanged_path_only':True})
        name = mod+'_gate_integrated_PROTOTYPE'
        brep = OUT/'brep'/(name+'.brep')
        BRepTools.Write_s(new,str(brep))
        finished[name] = new
        # Preserve assembly-up orientation as an explicit, support-required trial.
        # Upright printing keeps the Ø5.2 bore horizontal; slicer must be reviewed.
        bb = B.bounds(new)
        printed = B.move(new,dx=-bb[0],dy=-bb[1],dz=-bb[2])
        stl = OUT/'stl'/(name+'.stl')
        stl_check = write_stl(printed, stl)
        patch['removed_parts'] += oldnames + removed_hardware
        patch['added_parts'][name] = {
            'file': str(brep.relative_to(OUT)), 'kind':'PRINT','role':'gate','module':mod,
            'note':'Integrated original gate and hinge with four old joint bores filled. '
                   'Original servo and bearing interfaces retained; support-required experiment.'}
        patch['print_files'][name] = str(stl.relative_to(OUT))
        report['modules'][mod] = {
            'new_part':name,'bounds_mm':B.bounds(new),'volume_mm3':B.volume(new),
            'restored_joint_cavity_volume_mm3':B.volume(delta),'valid_one_solid':True,
            'old_material_removed_mm3':max(0.,B.volume(old)-cv(new,old)),
            'outer_bounds_preserved':True,
            'unchanged_interfaces':['gate journals','OEM wheel','centre screw path',
                                    'horn bolt paths','inward stop','open stop','cargo outer faces'],
            'removed_parts':oldnames+removed_hardware,
            'continuous_new_material_sweep_checks':sweeps,'tool_path_nonregression':tools,
            'print_translation_mm':[-bb[0],-bb[1],-bb[2]],
            'print_supports_required':True,'slicer_validation_complete':False,'STL':stl_check}
    step = OUT/'GATES_INTEGRATED_REVIEW.step'
    B.export_step(step,finished,'EASY_GATE_JOINT_EXPERIMENT')
    reread = read_parts(step)
    assert len(reread) == 2 and {r['name'] for r in reread} == set(finished)
    roundtrip = []
    for row in reread:
        original = finished[row['name']]
        assert row['valid'] and B.n_solids(row['shape']) == 1
        bd = max(abs(a-b) for a,b in zip(B.bounds(original),row['bounds']))
        vd = abs(B.volume(original)-row['volume'])
        assert bd < 1e-5 and vd < EPS
        roundtrip.append({'name':row['name'],'valid_one_solid':True,
                          'maximum_bounds_difference_mm':bd,'volume_difference_mm3':vd})
    report['step_roundtrip'] = {'sha256':sha(step),'parts':roundtrip}
    report['all_scoped_checks_pass'] = True
    report['mechanical_fastener_inventory_audit'] = {
        'A076_B_kit_confirmed_per_two_kits': {
            'servo':4,'OEM_wheel':4,'OEM_M2x4_self_tapping_centre_screw':4,
            'clamp_A':2,'clamp_B':2,'servo_extension':4,
            'M4_mounting_hardware_included':None,'metal_sleeves_included':None},
        'FIT0064_confirmed_per_two_kits': {
            'male_female_M3_nominal50_standoff':20,'M3x5_screw':20,'M3_nut':20,
            'actual_nut_dimensions_mm':None,'reserved_for_MF_roof':18,
            'remaining_before_other_uses':2},
        'ordered_screws': {'M3x8_countersunk_cross':5,'M3x10_socket':5,
                            'M3x20_socket':5,'M3x8_socket':40,'M3x12_socket':15,
                            'M3x30_socket':15,'M2p5x12_round_cross':25,'M2p5_nut':100},
        'baseline_servo_and_moving_joint_requirements': {
            'M4x25_and_M4_nut_pairs':8,'gate_horn_M3x12':4,'catch_M3x12':2,
            'gate_bearing_M3x20':4,'hook_horn_M3x20':4,
            'hook_axle_M3x10_countersunk':2,'gate_flap_M3x8_countersunk':8,
            'thin_M3_nut_AF5p5_H1p8':24,'washer_ID3p2_OD7_H0p5':16,
            'metal_sleeve_OD5_ID3_L5':4},
        'if_integrated_gate_experiment_is_selected': {
            'gate_flap_M3x8_countersunk':0,'thin_M3_nut_total_remaining':16,
            'additional_fasteners_introduced':0},
        'unresolved': [
            'No M4 bolts or nuts are confirmed in stock or official A076-B kit contents.',
            'No thin M3 nuts, metal sleeves or washers were explicitly ordered.',
            'Socket M3x10 is not a direct replacement for the existing countersunk hook axle.',
            'Eight M3x20 are needed across four hook-horn and four gate-bearing sites; only five ordered.',
            'Current separate motor candidate uses twelve ordinary M3 nuts; only two kit nuts remain '
            'after eighteen MF columns. Do not allocate the same nuts twice.',
            'Hook-horn M3x20 tip at Y=-44.7 is only 0.55 mm from the nominal servo envelope '
            'Y=-45.25. M3x30 cannot be substituted at the same head seat.',
            'Regular nut H2.4 would leave only 0.3 mm nominal tip beyond a hook-horn nut; '
            'actual usable thread/lead and wheel thickness are unverified.',
            'Known A076-B bracket Ø4.85 holes require a bearing/centering design if changing to M3; '
            'a smaller screw alone is not an adopted joint redesign.'],
        'selected_mechanical_strategy': 'Retain source motor/servo pivots and metal bearing hardware '
            'until actual servo identity and missing fastening parts are resolved. '
            'Only the flap-to-hinge fastener deletion is implemented here.',
        'sources': ['https://docs.m5stack.com/en/accessory/Servo_Kit_180',
                    'https://m5stack-doc.oss-cn-shenzhen.aliyuncs.com/1165/A076-servo-kit.pdf',
                    'https://www.dfrobot.com/product-210.html'],
        'physical_inventory_counted_by_agent':False}
    report['limitations'] = [
        'Current metadata contains MG92B legacy warnings conflicting with user A076-B order; '
        'this prototype does not decide which actuator is physically installed.',
        'A076-B clamp A/B offsets and OEM wheel thickness remain unverified.',
        'No stronger final fit or torque claim follows from removing joint hardware.',
        'No gate load, layer strength, fatigue, servo torque, powered cycle, actual tool/hand trial.',
        'Support-required upright trial orientation; support removal from the bore and journal surfaces '
        'and flatness must be reviewed in the actual slicer.',
        'The continuous clearance proof covers only added material versus modeled other parts and reserves; '
        'unchanged original gates retain prior limitations.',
        'Removed old camera M2 references may remain in conservative context bounds; '
        'they are far above the new material and do not affect this proof.']
    for relative,digest in hashes.items():
        assert sha(CAD/relative) == digest, ('Input changed',relative)
    for filename,data in [('verification.json',report),('replacements.json',patch)]:
        (OUT/filename).write_text(json.dumps(data,indent=2)+'\n')
    files = sorted(p for p in OUT.rglob('*') if p.is_file() and p.name!='manifest.json')
    manifest = {'generator_sha256':sha(Path(__file__)), 'manufacturing_release':False,
                'physical_fit_pass':False,'status':'ISOLATED_SUPPORT_REQUIRED_GATE_EXPERIMENT',
                'files':[{'file':str(p.relative_to(OUT)),'sha256':sha(p)} for p in files]}
    (OUT/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print('Scoped checks pass; support and physical qualification remain open.',flush=True)


if __name__ == '__main__':
    main()
