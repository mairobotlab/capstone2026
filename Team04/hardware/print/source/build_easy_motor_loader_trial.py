"""Build a current motor/loader coupon and independently audit seven trials.

Does not alter an existing print pack or CAD candidate. Output JSON distinguishes
exact local geometry from physical fitting, inaccessible context and strength.
"""
from pathlib import Path
import hashlib
import json
import sys
import numpy as np
import trimesh

HARDWARE=Path(__file__).resolve().parents[2]
CAD=HARDWARE/'cad'
sys.path.insert(0,str(CAD/'source'))
import cadlib as B
from prototype_easy_column_motor import load, pusher
from prototype_motor_can_clamp import rigid, placement, export_stl
from OCP.BRepTools import BRepTools
from OCP.BRepCheck import BRepCheck_Analyzer

CURRENT=CAD/'prototypes/easy-assembly-candidate'
EASY=CAD/'prototypes/easy-column-motor'
MOTOR=CAD/'prototypes/motor-can-clamp-p1'
OUT=HARDWARE/'print/easy-assembly-trials'
RAW=OUT/'source-motor-loader-trial'
STEP_SHA='9f3c6371657c244527af0d584f0644a984455469fa82dd1c233788bae87b4eb7'
EPS=.001


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def common(a,b):
    value=B.common_volume(a,b)
    if value is None:
        raise ValueError('Failed Boolean, not a passing result')
    return max(0.,value)


def symmetric_difference(a,b):
    return abs(B.volume(a)+B.volume(b)-2*common(a,b))


def main():
    RAW.mkdir(parents=True,exist_ok=True)
    inputs={}
    def record(path):
        inputs[str(path.relative_to(HARDWARE))]=sha(path)
    for path in (Path(__file__),CAD/'source/cadlib.py',CAD/'source/prototype_easy_column_motor.py',
                 CAD/'source/prototype_motor_can_clamp.py',CURRENT/'model-index.json',CURRENT/'manifest.json',
                 EASY/'manifest.json',EASY/'verification.json',MOTOR/'prototype-manifest.json'):
        record(path)
    index=json.loads((CURRENT/'model-index.json').read_text())
    assert index['source_step_sha256']==STEP_SHA
    assert sha(CURRENT/'MASCOT_EASY_ASSEMBLY_22_PRINTS.step')==STEP_SHA
    record(CURRENT/'MASCOT_EASY_ASSEMBLY_22_PRINTS.step')
    current_manifest=json.loads((CURRENT/'manifest.json').read_text())
    assert current_manifest['source_column_manifest_sha256']==sha(EASY/'manifest.json')
    current_hash={q['file']:q['sha256'] for q in current_manifest['files']}
    easy_hash={q['file']:q['sha256'] for q in json.loads((EASY/'manifest.json').read_text())['files']}
    easy_report=json.loads((EASY/'verification.json').read_text())
    easy_prints={p['name']:p for p in easy_report['prints']}
    motor_report=json.loads((MOTOR/'prototype-manifest.json').read_text())
    loaded={}
    def current(name):
        if name not in loaded:
            path=CURRENT/'brep'/(name+'.brep')
            assert sha(path)==current_hash[str(path.relative_to(CURRENT))]
            record(path);loaded[name]=load(path)
        return loaded[name]
    def input_brep(path,expected):
        assert sha(path)==expected
        record(path);return load(path)
    def trial_mesh(path):
        record(path)
        m=trimesh.load(path,force='mesh',process=True)
        assert m.is_watertight and m.is_winding_consistent and len(m.split())==1
        return m
    print('Cropping current rail with complete loader neighbourhood',flush=True)
    rail=current('HEAD_lower_L')
    crop=(55,98,40,96.5,7.9,40)
    coupon=B.common(rail,B.box(*crop))
    assert BRepCheck_Analyzer(coupon).IsValid() and B.n_solids(coupon)==1
    source_rotation=easy_prints['HEAD_lower_L']['print_rotation_matrix']
    oriented=rigid(coupon,source_rotation)
    translation=[-q for q in B.bounds(oriented)[:3]]
    oriented=B.move(oriented,*translation)
    brep=RAW/'CURRENT_MOTOR_LOADER_MOUNT.brep'
    stl=RAW/'CURRENT_MOTOR_LOADER_MOUNT.stl'
    assert BRepTools.Write_s(coupon,str(brep))
    mesh_checks=export_stl(oriented,stl)
    local_parts=[]
    def row(trial_id,name,source_stl,parent_name=None,**extra):
        m=trial_mesh(source_stl)
        result={'trial_id':trial_id,'name':name,'source_stl':str(source_stl.relative_to(HARDWARE)),
                'source_stl_sha256':sha(source_stl),'parent_part':parent_name,
                'candidate_step_sha256':STEP_SHA,'stl_watertight':True,'stl_connected_components':1,
                'print_dimensions_mm':m.extents.tolist(),'physical_fit_pass':False,**extra}
        local_parts.append(result)
        return result
    motor_row=row('motor_mount','CURRENT_MOTOR_LOADER_MOUNT',stl,'HEAD_lower_L',
                  source_brep=str(brep.relative_to(HARDWARE)),source_brep_sha256=sha(brep),
                  parent_brep_sha256=sha(CURRENT/'brep/HEAD_lower_L.brep'),
                  crop_bounds_order='x0,x1,y0,y1,z0,z1',crop_bounds_mm=list(crop),
                  direct_crop=True,print_rotation_matrix=source_rotation,print_translation_mm=translation,
                  same_layer_direction_as_parent=True,original_bed_plane_preserved='worldY40',
                  mesh_checks=mesh_checks)
    # Both nut tracks and the full 20mm loader movement neighbourhood are kept.
    # Dilated boxes include actual nearby wall material, not only empty sweep.
    retained=[]
    for x in (63,87):
        domain=B.fuse(B.box(x-2.2,x+2.2,47.55,87.95,14.1,16.5),
                      B.box(x-2.2,x+2.2,47.55,70.95,14.1,35.2),
                      B.box(x-6.2,x+6.2,45.55,72.95,32.8,37.2),
                      B.box(x-3.4,x+3.4,67.55,93.45,13.9,16.9))
        expected=B.common(rail,domain);actual=B.common(coupon,domain)
        error=symmetric_difference(expected,actual)
        assert error<EPS
        retained.append({'bolt_axis_x_mm':x,'nearby_material_symmetric_difference_mm3':error,
                         'comparison_margin_mm':.2,'scope':'Expanded loader sweep and nut-track neighbourhood on current HEAD lower L; margin is a numerical coverage audit, not a print-tolerance recommendation.'})
    motor_row['complete_loader_and_nut_track_neighbourhood']=retained
    cap_row=next(q for q in motor_report['printed_replacements'] if q['name']=='HEAD_motor_cap_1')
    cap=input_brep(MOTOR/cap_row['brep'],cap_row['brep_sha256'])
    cap_matches=[];core_matches=[]
    old_bounds=(58,92,74,96.5,8,31)
    core=B.common(rail,B.box(*old_bounds))
    for module,dx in (('HEAD',0),('CHEST',150),('ABDOMEN',300)):
        for side,letter in ((1,'L'),(-1,'R')):
            cap_name=f'{module}_motor_cap_{side}'
            error=symmetric_difference(placement(cap,dx,side),current(cap_name))
            assert error<EPS
            cap_matches.append({'part':cap_name,'rigid_copy_difference_mm3':error})
            area=placement(B.box(*old_bounds),dx,side)
            error=symmetric_difference(placement(core,dx,side),B.common(current(module+'_lower_'+letter),area))
            assert error<EPS
            core_matches.append({'part':module+'_lower_'+letter,'motor_core_difference_mm3':error})
    motor_row['six_current_motor_core_matches']=core_matches
    row('motor_cap','HEAD_motor_cap_1',MOTOR/cap_row['stl'],'HEAD_motor_cap_1',
        same_layer_direction_as_parent=True,source_brep_sha256=cap_row['brep_sha256'],
        six_current_cap_matches=cap_matches)
    loader=easy_prints['MOTOR_NUT_LOADER_TOOL']
    rail_bindings=[]
    for module in ('HEAD','CHEST','ABDOMEN'):
        for side in ('L','R'):
            name=module+'_lower_'+side
            relative='brep/'+name+'.brep'
            assert current_hash[relative]==easy_hash[relative]
            rail_bindings.append({'part':name,'current_and_verified_source_brep_sha256':current_hash[relative]})
    assert easy_report['motor_loader_pass'] and len(easy_report['motor_loader_checks'])==12
    for check in easy_report['motor_loader_checks']:
        assert max(check['intersections_mm3'])<EPS
    row('motor_loader','MOTOR_NUT_LOADER_TOOL',EASY/loader['stl'],None,
        current_bare_rail_sweeps_reused_from=str((EASY/'verification.json').relative_to(HARDWARE)),
        current_and_verified_rail_file_bindings=rail_bindings,
        inherited_verified_positions=12,assembly_only_tool=True,
        operation_order='Use before columns, motor, wheels, upper roof, electronics and cables; remove tool before continuing.')
    crops=[('column_lower','EASY_LOWER_JOINT_TRIAL','HEAD_lower_L',(84,100,45,61,8.19,16)),
           ('column_upper_socket','EASY_UPPER_SHALLOW_TRIAL','HEAD_upper_base',(84,100,45,61,63.9,71)),
           ('column_upper_servo_adjacent','EASY_UPPER_SERVO_ADJACENT_TRIAL','HEAD_upper_base',(104,120,-61,-45,63.9,86)),
           ('column_upper_countersunk','EASY_UPPER_CSK_BATTERY_TRIAL','HEAD_upper_base',(0,13,-82,-66,63.9,74.1))]
    print('Comparing four current column coupons with exact parent crops',flush=True)
    for tid,name,parent,crop_bounds in crops:
        source=easy_prints[name];path=EASY/source['brep']
        got=input_brep(path,easy_hash[source['brep']])
        expected=B.common(current(parent),B.box(*crop_bounds))
        error=symmetric_difference(got,expected)
        assert error<EPS and np.allclose(B.bounds(got),B.bounds(expected),atol=1e-5,rtol=0)
        assert source['print_rotation_matrix']==easy_prints[parent]['print_rotation_matrix']
        trial=row(tid,name,EASY/source['stl'],parent,direct_crop=True,
                  crop_bounds_order='x0,x1,y0,y1,z0,z1',crop_bounds_mm=list(crop_bounds),
                  parent_brep_sha256=sha(CURRENT/'brep'/(parent+'.brep')),
                  source_brep=str(path.relative_to(HARDWARE)),source_brep_sha256=sha(path),
                  exact_crop_symmetric_difference_mm3=error,
                  same_layer_direction_as_parent=True,print_rotation_matrix=source['print_rotation_matrix'])
        if tid=='column_upper_servo_adjacent':
            shifted=B.move(current('CHEST_upper_base'),dx=-150)
            error=symmetric_difference(got,B.common(shifted,B.box(*crop_bounds)))
            assert error<EPS
            trial['CHEST_corresponding_crop_difference_mm3']=error
            trial['column_axis_local_mm']=[112,-52.5]
        if tid=='column_upper_countersunk':
            trial['does_not_reproduce_full_battery_bay']=True
            trial['does_not_qualify_actual_countersunk_head_angle_or_full_part_battery_clearance']=True
    old=motor_report['fit_coupon']
    old_coupon=input_brep(MOTOR/old['brep'],old['brep_sha256'])
    old_core_difference=symmetric_difference(old_coupon,core)
    assert old_core_difference<EPS
    artifact={'candidate_step_sha256':STEP_SHA,'generator_sha256':sha(Path(__file__)),
              'source_part':'HEAD_lower_L','source_brep_sha256':sha(CURRENT/'brep/HEAD_lower_L.brep'),
              'crop_bounds_mm':list(crop),'crop_order':'x0,x1,y0,y1,z0,z1',
              'source_coordinate_bounds_mm':B.bounds(coupon),'print_rotation_matrix':source_rotation,
              'print_translation_mm':translation,'print_dimensions_mm':motor_row['print_dimensions_mm'],
              'mesh_checks':mesh_checks,'manufacturing_release':False,'physical_fit_pass':False,
              'files':[{'file':p.name,'sha256':sha(p)} for p in (brep,stl)]}
    (RAW/'manifest.json').write_text(json.dumps(artifact,indent=2)+'\n')
    report={'status':'pass_with_scope_limits','nominal_representativeness_pass':True,
            'candidate_step_sha256':STEP_SHA,'source_candidate_print_count':22,
            'recommended_motor_trial_file':str(stl.relative_to(HARDWARE)),
            'recommended_motor_trial_sha256':sha(stl),
            'generator_sha256':sha(Path(__file__)),'source_sha256':inputs,'trials':local_parts,
            'rejected_legacy_motor_trial':{'file':str((MOTOR/old['stl']).relative_to(HARDWARE)),
                'sha256':old['stl_sha256'],'local_motor_core_still_matches_mm3':old_core_difference,
                'status':'valid_local_motor_fit_excerpt_but_not_a_loader_trial',
                'reason':'Legacy cropY74..96.5 starts at actual materialY75; it omits the originalY40 passage wall, rear nut-track entry and loader handle/20mm approach. It can falsely clear a loader which hits omitted chassis material.'},
            'required_sequence':['Inspect printed passages','Load motor nuts using bare new motor coupon and loader','Remove loader',
                                 'Test lower nut/stud and each of three upper fastener arrangements','Fit motor with cap and bolts'],
            'physical_fit_pass':False,'manufacturing_release':False,
            'limits':['Small crops cannot reproduce large-part shrink/warp, full rail/roof strength, or entire fixture support stiffness.',
                      'Bare-print access does not prove tool access with columns, wheels, electronics, motor plugs or cables installed.',
                      'CSK coupon tests seating only; battery clearance must also be checked on the full upper part with actual battery.',
                      'Current A076-B body/clamp fit, actual screw geometry, torque, operating retention, power and motion remain unqualified.',
                      'Four column coupons are exact current HEAD cuts; they do not reproduce every remote structure around all18 columns.']}
    for relative,expected in inputs.items():
        assert sha(HARDWARE/relative)==expected,'Input changed during audit: '+relative
    (OUT/'audit-test-representativeness.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({'status':report['status'],'trials':len(local_parts),
                      'motor_trial':str(stl),'print_dimensions_mm':motor_row['print_dimensions_mm']}),flush=True)


if __name__=='__main__':
    main()
