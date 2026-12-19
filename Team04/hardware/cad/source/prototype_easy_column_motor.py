"""MF-stud-down column trial and removable motor-nut loading tool.

Preserves chassis pose; two declared column axes shift+Y0.5mm. Requires physical nut, stud, female-depth,
print and torque trials; does not create or qualify a plastic structural nut.
"""
from pathlib import Path
import hashlib
import json
import math
import sys
import numpy as np

import cadlib as B
from audit_motor_mount import read_checked
from prototype_mf_column_joint import hexz, XY
from prototype_motor_can_clamp import export_stl, rigid, placement
from support_free import unify
from step_io import read_parts
from OCP.BRep import BRep_Builder
from OCP.BRepTools import BRepTools
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.TopoDS import TopoDS_Shape

CAD = Path(__file__).resolve().parents[1]
OUT = CAD / 'prototypes/easy-column-motor'
MODULES = {'HEAD':0, 'CHEST':150, 'ABDOMEN':300}
BASE_SHA = 'a981a0133f095adbbbda7b63b49c813b758cbc05c84323756cb8e1839a5234f7'
PARENT_SHA = 'd3d4154abb01fe05ee852e191a2fef83c608b6d9613e0a5d48fcaf763e18a6cf'
EPS = .001


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def common(a,b):
    value = B.common_volume(a,b)
    if value is None:
        raise ValueError('Boolean failure is not clearance')
    return max(0.,value)


def load(path):
    shape = TopoDS_Shape()
    if not BRepTools.Read_s(shape,str(path),BRep_Builder()) or not BRepCheck_Analyzer(shape).IsValid():
        raise ValueError('Invalid source BREP: '+str(path))
    return shape


def joint_y(module,xl,y):
    return y+.5 if module in ('HEAD','CHEST') and (xl,y)==(112,-53) else y


def uses_csk(xl,y):
    return (xl,y)==(5,-74)


def csk_reference(x,y):
    # Explicit design envelope, NOT a measured/ISO-certified purchased head.
    # Overall8mm includes the 90deg head: top68, tip60, nominal insertion4.
    return B.fuse(B.cylz(x,y,60,1.5,6.5),B.conez(x,y,66.5,1.5,3.0,1.5))


def roof_joint(roof, mf_roof, baseline, dx,module):
    # MF male-up revision added material only. Remove precisely that added
    # material to recover original bores without undoing camera-tape geometry.
    roof = B.cut(roof,B.cut(mf_roof,baseline))
    for xl,y in XY:
        x=dx+xl
        yy=joint_y(module,xl,y)
        if yy!=y:
            # Existing round head counterbore stays centred at its old location;
            # its radius3.65 accommodates the offset radius2.84 screw head.
            # Only the small through bore and matched lower axis move0.5mm.
            roof=B.fuse(roof,B.cylz(x,y,64,1.65,3.9))
        if uses_csk(xl,y):
            roof=B.fuse(roof,B.cylz(x,y,66.5,3.65,1.5))
            roof=B.cut(roof,B.cylz(x,yy,63.9,1.65,2.75),B.conez(x,yy,66.65,1.65,3.,1.35))
        else:
            roof=B.fuse(roof,B.cylz(x,y,66.5,3.65,1.4))
            roof=B.cut(roof,B.cylz(x,yy,63.9,1.65,4.1))
    return unify(roof)


def lower_joint(rail, dx, side,module):
    for xl,y in XY:
        if (y>0) != (side>0):
            continue
        x=dx+xl
        yy=joint_y(module,xl,y)
        if yy!=y:
            rail=B.fuse(rail,B.cylz(x,y,10.1,1.65,3.9))
        # Full-depth bottom-open captive-nut collar, rather than a shallow
        # 0.9mm hex impression in the existing floor. Bearing web stays3mm.
        rail=B.fuse(rail,B.cylz(x,yy,8.2,4.5,1.9))
        rail=B.cut(rail,hexz(x,yy,5.8,8.19,11.0),B.cylz(x,yy,11,1.65,3.1))
    return unify(rail)


def column(x,y):
    body=hexz(x,y,5.,14.,64.)
    body=B.fuse(body,B.cylz(x,y,8.,1.5,6.))
    return B.cut(body,B.cylz(x,y,59.5,1.5,5.))


def nut(x,y):
    return B.cut(hexz(x,y,5.5,8.6,11.),B.cylz(x,y,8.5,1.5,2.6))


def pusher():
    # Flat temporary tool: narrow blade follows the existing rear nut track.
    # Front edge meets the nominal nut's rear flat at y87.75.
    return B.fuse(B.box(61,65,67.75,87.75,14.3,16.3),
                  B.box(61,65,67.75,70.75,14.3,35),
                  B.box(57,69,65.75,72.75,33,37))


def save_print(name,shape,rotation,files):
    if not BRepCheck_Analyzer(shape).IsValid() or B.n_solids(shape)!=1:
        raise ValueError('Print is not one valid solid: '+name)
    brep=Path('brep')/(name+'.brep')
    assert BRepTools.Write_s(shape,str(OUT/brep))
    oriented=rigid(shape,rotation)
    shift=[-v for v in B.bounds(oriented)[:3]]
    oriented=B.move(oriented,*shift)
    stl=Path('stl')/(name+'.stl')
    checks=export_stl(oriented,OUT/stl)
    files.extend([brep,stl])
    return {'name':name,'brep':brep.as_posix(),'stl':stl.as_posix(),
            'print_rotation_matrix':np.asarray(rotation).tolist(),'print_translation_mm':shift,
            'bounds_mm':B.bounds(shape),'checks':checks}


def main():
    for folder in ('brep','stl','references'):
        (OUT/folder).mkdir(parents=True,exist_ok=True)
    script_sha=sha(Path(__file__))
    index=json.loads((CAD/'model-index.json').read_text())
    assert index['source_step_sha256']==BASE_SHA
    parent=json.loads((CAD/'prototypes/arrival-fit-candidate/model-index.json').read_text())
    assert parent['source_step_sha256']==PARENT_SHA
    latest_index=CAD/'prototypes/arrival-fit-tape-camera/model-index.json'
    latest=json.loads(latest_index.read_text())
    hashes={str(latest_index.relative_to(CAD)):sha(latest_index)}
    for relative in ('MASCOT.step','model-index.json','prototypes/arrival-fit-candidate/model-index.json',
                     'prototypes/arrival-fit-candidate/baseline-cache-provenance.json',
                     'source/cadlib.py','source/support_free.py','source/audit_motor_mount.py','source/step_io.py',
                     'source/prototype_mf_column_joint.py','source/prototype_motor_can_clamp.py',
                     '../print/source/build_fit_coupons.py','../parts/source/audit_motor_supplier_surfaces.py',
                     '../print/layout/layout-checks.json'):
        hashes[relative]=sha(CAD/relative)
    assert sha(CAD/'MASCOT.step')==BASE_SHA
    assert latest['source_step_sha256']=='bfb2c0b6851671ed27dfe9f5e81b7b83065a1e43e4f3cb0775dc0a4ea0a988ca'
    proven_cache=json.loads((CAD/'prototypes/arrival-fit-candidate/baseline-cache-provenance.json').read_text())['cache_sha256_before']
    expected_inputs={}
    for folder in ('camera-tape-mount','mf-column-joint'):
        p=CAD/'prototypes'/folder/'manifest.json'
        hashes[str(p.relative_to(CAD))]=sha(p)
        for row in json.loads(p.read_text())['files']:
            expected_inputs[p.parent/row['file']]=row['sha256']
    p=CAD/'prototypes/motor-can-clamp-p1/prototype-manifest.json'
    hashes[str(p.relative_to(CAD))]=sha(p)
    for row in json.loads(p.read_text())['printed_replacements']:
        expected_inputs[p.parent/row['brep']]=row['brep_sha256']
    mf_patch_path=CAD/'prototypes/mf-column-joint/replacements.json'
    mf_patch=json.loads(mf_patch_path.read_text())
    hashes[str(mf_patch_path.relative_to(CAD))]=sha(mf_patch_path)
    def tracked(path):
        assert sha(path)==expected_inputs[path],'Source artifact differs from audited manifest'
        hashes[str(path.relative_to(CAD))]=sha(path)
        return load(path)
    def original(name):
        path=CAD/'cache'/(name+'.brep')
        hashes[str(path.relative_to(CAD))]=sha(path)
        assert hashes[str(path.relative_to(CAD))]==proven_cache[name],'Baseline cache differs from fresh-master proof'
        return read_checked(name,index)
    layout=json.loads((CAD.parent/'print/layout/layout-checks.json').read_text())
    rotations={r['name']:np.asarray(r['rotation_matrix']) for p in layout['modules'] for r in p['rows']}
    shapes,source_shapes,rows,refs={},{},[],{}
    for module,dx in MODULES.items():
        print('Building easy joints:',module,flush=True)
        n=module+'_upper_base'
        old=tracked(CAD/'prototypes/camera-tape-mount/brep'/(n+'.brep'))
        source_shapes[n]=old
        mf=tracked(mf_patch_path.parent/mf_patch['replacements'][n])
        shapes[n]=roof_joint(old,mf,original(n),dx,module)
        for side,letter in ((1,'L'),(-1,'R')):
            n=module+'_lower_'+letter
            old=tracked(CAD/'prototypes/motor-can-clamp-p1/brep'/(n+'.brep'))
            source_shapes[n]=old
            shapes[n]=lower_joint(old,dx,side,module)
        for xl,y in XY:
            x=dx+xl
            old_y=y
            y=joint_y(module,xl,y)
            rail=shapes[module+'_lower_'+('L' if y>0 else 'R')]
            roof=shapes[module+'_upper_base']
            col,nn=column(x,y),nut(x,y)
            csk=uses_csk(xl,old_y)
            bolt=csk_reference(x,y) if csk else B.move(original(f'{module}_upper_M3x8_{xl}_{old_y}'),dy=y-old_y,dz=1.4)
            key=f'{module}_{xl}_{old_y}'
            refs[key+'_MF_STUD_DOWN_REF']=(col,module,'structure_standoff')
            refs[key+'_M3_LOWER_NUT_REF']=(nn,module,'structure_lower_nut')
            refs[key+('_M3x8_CSK_UPPER_BOLT_REF' if csk else '_M3x8_UPPER_BOLT_REF')]=(bolt,module,'structure_upper_bolt')
            # Fully filled envelopes are conservative for insertion/tool access.
            nut_drop=hexz(x,y,5.5,-10,11.)
            head_drop=B.fuse(B.conez(x,y,66.5,1.5,3.,1.5),B.cylz(x,y,68,3.,52)) if csk else B.cylz(x,y,67.9,2.84,52.1)
            allen=B.cylz(x,y,67.3 if csk else 69.4,1.5,52.7 if csk else 50.6)
            rotation=B.cylz(x,y,14,3.5,50)
            bearing_ring=B.cut(B.cylz(x,y,11,5.8/math.sqrt(3),3),B.cylz(x,y,10.9,1.65,3.2))
            checks={'lower_nut_drop_from_below':common(nut_drop,rail),
                    'upper_bolt_head_straight_drop':common(head_drop,roof),
                    'upper_driver_straight_access':common(allen,roof),
                    'column_rotation_bare_lower_rail':common(rotation,rail),
                    'column_to_lower':common(col,rail),'column_to_roof':common(col,roof),
                    'nut_to_lower':common(nn,rail),'bolt_to_roof':common(bolt,roof),
                    'missing_3mm_bearing_web':max(0.,B.volume(bearing_ring)-common(bearing_ring,rail))}
            print(key,checks,flush=True)
            rows.append({'name':key,'module':module,'xy_world_mm':[x,y],'old_xy_world_mm':[x,old_y],
                         'lower_bearing_z_mm':11.,'remaining_lower_bearing_web_mm':3.,
                         'nut_z_mm':[8.6,11.],'stud_tip_z_mm':8.,'stud_beyond_nut_mm':.6,
                         'upper_fastener_kind':'M3x8 countersunk design envelope' if csk else 'M3x8 socket',
                         'upper_bolt_flat_bearing_z_mm':None if csk else 67.9,
                         'upper_head_top_z_mm':68. if csk else 70.9,'upper_bolt_tip_z_mm':60. if csk else 59.9,
                         'upper_counterbore_fill_top_z_mm':68. if csk else 67.9,
                         'nominal_female_engagement_mm':4. if csk else 4.1,
                         'countersink_minimum_web_mm':2.65 if csk else None,'checks_mm3':checks})
    if any(v>EPS for row in rows for v in row['checks_mm3'].values()):
        (OUT/'diagnostic.json').write_text(json.dumps(rows,indent=2)+'\n')
        raise ValueError('Assembly access/fit failed; see diagnostic')
    print('Local joint fits and straight access pass',flush=True)
    # Preserve camera/motor and all unrelated geometry outside these domains.
    preservation=[]
    for name,shape in shapes.items():
        module=name.split('_')[0]; dx=MODULES[module]
        regions=[]
        for xl,y in XY:
            if 'lower_L' in name and y<0 or 'lower_R' in name and y>0:
                continue
            z0,z1=(63.9,74.01) if name.endswith('upper_base') else (8.19,14.01)
            radius=5.01 if joint_y(module,xl,y)!=y else 4.51
            regions.append(B.cylz(dx+xl,y,z0,radius,z1-z0))
        domain=B.fuse(*regions)
        outside_new=B.cut(shape,domain)
        outside_old=B.cut(source_shapes[name],domain)
        difference=abs(B.volume(outside_new)+B.volume(outside_old)-2*common(outside_new,outside_old))
        assert difference<EPS,(name,difference)
        preservation.append({'part':name,'outside_declared_joint_regions_difference_mm3':difference})
    # Motor clamp geometry remains unchanged; a removable loader addresses the
    # existing twenty-millimetre nut insertion reach without altering retention.
    tool=pusher(); tool_checks=[]
    for module,dx in MODULES.items():
        for side,letter in ((1,'L'),(-1,'R')):
            rail=shapes[module+'_lower_'+letter]
            for x in (63,87):
                placed=placement(B.move(tool,dx=x-63),dx,side)
                sweep=placement(B.fuse(B.box(x-2,x+2,47.75,87.75,14.3,16.3),
                                        B.box(x-2,x+2,47.75,70.75,14.3,35),
                                        B.box(x-6,x+6,45.75,72.75,33,37)),dx,side)
                # The handle stays outside the slot; sample complete tool at
                # 0/10/20mm withdrawal and exactly sweep its three box features.
                vals=[common(placement(B.move(tool,dx=x-63,dy=-d),dx,side),rail) for d in (0,10,20)]
                vals.append(common(sweep,rail))
                tool_checks.append({'module':module,'side':side,'x_local_mm':x,'intersections_mm3':vals})
    tool_pass=all(v<EPS for row in tool_checks for v in row['intersections_mm3'])
    print('Motor loader clearance',tool_pass,tool_checks,flush=True)
    files,prints,added,removed=[],[],{},[]
    for name,shape in shapes.items():
        prints.append(save_print(name,shape,rotations[name],files))
    if tool_pass:
        prints.append(save_print('MOTOR_NUT_LOADER_TOOL',tool,np.eye(3),files))
    # Small source-faithful coupons retain the parent part's print orientation.
    for name,parent_name,bounds in (
            ('EASY_LOWER_JOINT_TRIAL','HEAD_lower_L',(84,100,45,61,8.19,16)),
            ('EASY_UPPER_SHALLOW_TRIAL','HEAD_upper_base',(84,100,45,61,63.9,71)),
            ('EASY_UPPER_CSK_BATTERY_TRIAL','HEAD_upper_base',(0,13,-82,-66,63.9,74.1)),
            ('EASY_UPPER_SERVO_ADJACENT_TRIAL','HEAD_upper_base',(104,120,-61,-45,63.9,86))):
        coupon=B.common(shapes[parent_name],B.box(*bounds))
        prints.append(save_print(name,coupon,rotations[parent_name],files))
    for name,(shape,module,role) in refs.items():
        rel=Path('references')/(name+'.brep')
        assert BRepTools.Write_s(shape,str(OUT/rel));files.append(rel)
        added[name]={'file':rel.as_posix(),'module':module,'kind':'HARDWARE_REF','role':role,
                     'note':'MF stud-down candidate; AF5 body/stud6/nutAF5.5x2.4 and usable female depth remain unmeasured. Top nominal insertion is4.0 at local(5,-74) countersunk joints and4.1 at socket joints. Actual thread fit/preload unqualified.'}
        if '_CSK_' in name:
            added[name]['note']='Owned Phillips M3x8 countersunk screw candidate; overall length8 includes head. Explicit unmeasured head design envelope:90deg,OD6,topZ68,tipZ60,female insertion4.0. Requires integrated gate to free this screw stock; no ISO-exact or actual-head-fit claim.'
    for module in MODULES:
        obsolete=OUT/'references'/f'{module}_5_-74_M3x8_UPPER_BOLT_REF.brep'
        if obsolete.exists():
            obsolete.unlink()
        for xl,y in XY:
            removed += [f'{module}_{xl}_{y}_MF_column_ref',f'{module}_{xl}_{y}_M3_nut_ref',f'{module}_lower_M3x8_{xl}_{y}']
    metadata={name:{'note':'Easy-assembly MF stud-down revision: bottom-open full-depth captive nuts; top straight M3x8 insertion. Previous camera/motor features retained outside declared joint regions. Physical fit/preload unqualified.'} for name in shapes}
    for name in metadata:
        if name.endswith('upper_base'):
            metadata[name]['note']+=' Battery-adjacent local(5,-74) uses owned M3x8 countersunk screw, nominal90deg/OD6 head atZ68; actual head unmeasured, integrated gate stock allocation required.'
        if name.split('_')[0] in ('HEAD','CHEST') and (name.endswith('upper_base') or name.endswith('lower_R')):
            metadata[name]['note']+=' Local column/through-bore/nut axis(112,-53) moved to(112,-52.5); original round head-counterbore and servoM4 pocket retained.'
    patch={'parent_step_sha256':PARENT_SHA,'parent_printed_step_sha256':latest.get('source_step_sha256'),
           'replacements':{p['name']:p['brep'] for p in prints if p['name'] in shapes},
           'print_files':{p['name']:p['stl'] for p in prints if p['name'] in shapes},
           'removed_parts':removed,'added_parts':added,'replacement_metadata':metadata}
    (OUT/'replacements.json').write_text(json.dumps(patch,indent=2)+'\n');files.append(Path('replacements.json'))
    report={'generator_sha256':script_sha,'source_sha256':hashes,'manufacturing_release':False,'physical_fit_pass':False,
            'joints':rows,'unaffected_geometry':preservation,'motor_loader_checks':tool_checks,'motor_loader_pass':tool_pass,
            'prints':prints,'actual_user_hardware':{'servo_model':'A076-B','servo_quantity':4,
                'additional_motor_bundled_M3_nuts_minimum':10,'source':'Latest explicit user confirmation; physical dimensions unmeasured'},
            'inventory':{'M3x8_socket_top_bolts_required':15,'reuse_previous_lower_M3x8':15,
                                        'M3x8_countersunk_top_bolts_required':3,'ordered_M3x8_countersunk_available':5,
                                        'requires_integrated_gate_to_release_countersunk_stock':True,
                                        'M3_nuts_columns':18,'M3_nuts_motors':12,'total_M3_nuts_required':30,
                                        'FIT_kit_M3_nuts_user_reported':20,'additional_motor_M3_nuts_user_reported_minimum':10,
                                        'minimum_user_reported_available_M3_nuts':30,'quantity_coverage_user_reported':True,
                                        'nut_AF_and_thickness_measured':False},
            'limitations':['Stud6mm and female usable depth>=4.1mm plus thread entrance/bottom clearance are not measurements.',
                           'Nut/bolt insertion and column rotation tested on detached bare print geometry, before wheels/motors/electronics.',
                           'No hand/tool-grip volume, force, torque, vibration, creep, actual print tolerance or chassis-wide modified hardware collision release.',
                           'User confirms actual A076-B x4. This bare-print audit does not substitute the inherited MG92B reference for actual A076-B body/bracket geometry.']}
    (OUT/'verification.json').write_text(json.dumps(report,indent=2)+'\n');files.append(Path('verification.json'))
    assembly_shapes={**shapes,**{n:q[0] for n,q in refs.items()}}
    B.export_step(OUT/'EASY_COLUMN_PRINTS_AND_REFS.step',assembly_shapes,'EASY_COLUMN_MOTOR_TRIAL')
    readback=read_parts(OUT/'EASY_COLUMN_PRINTS_AND_REFS.step')
    assert {p['name'] for p in readback}==set(assembly_shapes)
    for part in readback:
        expected=assembly_shapes[part['name']]
        assert part['valid'] and max(abs(a-b) for a,b in zip(part['bounds'],B.bounds(expected)))<1e-4
        assert abs(part['volume']-B.volume(expected))<max(.001,abs(part['volume'])*1e-6)
    report['step_roundtrip']={'parts':len(readback),'all_valid':True,'bounds_and_volumes_match':True}
    (OUT/'verification.json').write_text(json.dumps(report,indent=2)+'\n')
    files.append(Path('EASY_COLUMN_PRINTS_AND_REFS.step'))
    if (OUT/'README.md').exists():
        files.append(Path('README.md'))
    for rel,expected in hashes.items():
        assert sha(CAD/rel)==expected,'Input changed: '+rel
    assert sha(Path(__file__))==script_sha
    (OUT/'manifest.json').write_text(json.dumps({'manufacturing_release':False,'generator_sha256':script_sha,
        'files':[{'file':p.as_posix(),'sha256':sha(OUT/p)} for p in files]},indent=2)+'\n')
    print(json.dumps({'modified_prints':len(shapes),'joints':len(rows),'motor_loader':tool_pass,'nominal_joint_checks_pass':True}),flush=True)


if __name__=='__main__':
    main()
