"""Use two owned M3x10 socket screws on the stationary hook axles.

Only HEAD/CHEST roof axle-ear countersinks are filled and given a shallow
0.4mm socket counterbore and original3.2mm shaft clearance. Moving hooks, metal
sleeves, washers and thin nuts stay unchanged. Never modifies the frozen22.
"""
from pathlib import Path
import hashlib
import json
import math
import numpy as np

import cadlib as B
from build_arrival_candidate import load_brep
from prototype_mf_column_joint import write_stl
from support_free import unify
from step_io import read_parts
from OCP.BRepTools import BRepTools
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

CAD=Path(__file__).resolve().parents[1]
ROOT=CAD.parents[1]
PARENT=CAD/'prototypes/easy-assembly-candidate'
OUT=CAD/'prototypes/stock-servo-fasteners'
EPS=.001
HEAD_SEAT=-23.4
AXLE_TIP=HEAD_SEAT-10.
HEAD_OUTER=HEAD_SEAT+3.


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def cv(a,b):
    v=B.common_volume(a,b)
    assert v is not None,'Boolean failure cannot pass'
    return max(0.,v)


def overlaps(a,b):
    return all(min(a[i+3],b[i+3])-max(a[i],b[i])>1e-5 for i in range(3))


def main():
    hashes={}
    def track(p,expected=None):
        value=sha(p)
        if expected is not None:assert value==expected,str(p)
        hashes[str(p.relative_to(ROOT))]=value
        return p
    def read_json(p,expected=None):
        return json.loads(track(p,expected).read_text())
    track(Path(__file__))
    for helper in ['cadlib.py','build_arrival_candidate.py','prototype_mf_column_joint.py','support_free.py','step_io.py']:
        track(CAD/'source'/helper)
    parent_manifest=read_json(PARENT/'manifest.json')
    for row in parent_manifest['files']:
        track(PARENT/row['file'],row['sha256'])
    parent=read_json(PARENT/'model-index.json')
    parent_verification=read_json(PARENT/'verification.json')
    assert parent_verification['all_scoped_nominal_checks_pass']
    assert len(parent['parts'])==22
    ARR=CAD/'prototypes/arrival-fit-candidate'
    old=read_json(ARR/'model-index.json')
    cache=read_json(ARR/'baseline-cache-provenance.json')
    assert cache['status']=='EXACT_MASTER_IMPORT_CACHE_MATCH'
    assert cache['cache_sha256_before']==cache['cache_sha256_after']
    track(CAD/'MASCOT.step',cache['source_step_sha256'])
    meta={n:dict(q) for n,q in old['parts'].items()}
    paths={};expected={};loaded={}
    for folder in ['arrival-fit-candidate','arrival-fit-tape-camera','camera-tape-mount',
                   'mf-column-joint','easy-column-motor','easy-servo-joints','pi45-common-layout']:
        directory=CAD/'prototypes'/folder
        manifest=read_json(directory/'manifest.json')
        for row in manifest['files']:expected[directory/row['file']]=row['sha256']
    for row in parent_manifest['files']:expected[PARENT/row['file']]=row['sha256']
    motor=CAD/'prototypes/motor-can-clamp-p1'
    mm=read_json(motor/'prototype-manifest.json')
    for row in mm['printed_replacements']:expected[motor/row['brep']]=row['brep_sha256']
    for row in mm['hardware_policy']['replace_candidate_nuts']+mm['hardware_policy']['supplier_surface_overlays']:
        expected[motor/row['brep']]=row['sha256']
    for folder in ['motor-can-clamp-p1','mf-column-joint']:
        d=CAD/'prototypes'/folder;p=read_json(d/'replacements.json')
        for n,q in p.get('added_parts',{}).items():paths[n]=d/q['file']
        for n,rel in p['replacements'].items():paths[n]=d/rel
    for n,q in meta.items():
        if q['role']=='pi_common_layout':paths[n]=CAD/'prototypes/pi45-common-layout/brep/Pi5'/(n+'.brep')
        elif q['role']!='c1_sensor_fastener' and n not in paths:paths[n]=CAD/'cache'/(n+'.brep')
    for folder in ['camera-tape-mount','easy-column-motor','easy-servo-joints']:
        d=CAD/'prototypes'/folder;p=read_json(d/'replacements.json')
        for n in p.get('removed_parts',[]):meta.pop(n,None);paths.pop(n,None)
        for n,q in p.get('added_parts',{}).items():meta[n]=dict(q);paths[n]=d/q['file']
        for n,rel in p.get('replacements',{}).items():paths[n]=d/rel
    for n,q in parent['parts'].items():meta[n]=dict(q);paths[n]=PARENT/'brep'/(n+'.brep')
    assert {n for n,q in meta.items() if q['kind']=='PRINT'}==set(parent['parts'])
    def load(n):
        if n not in loaded:
            assert n in paths,'Unresolved potentially intersecting reference: '+n
            p=paths[n]
            digest=cache['cache_sha256_before'][n] if p.parent==CAD/'cache' else expected[p]
            loaded[n]=load_brep(track(p,digest))
            bb=B.bounds(loaded[n])
            if 'bounds_mm' in meta[n]:assert max(abs(a-b) for a,b in zip(bb,meta[n]['bounds_mm']))<.001
            meta[n]['bounds_mm']=bb
        return loaded[n]
    for n,q in meta.items():
        if 'bounds_mm' not in q:load(n)
    for sub in ['brep','stl','references']:(OUT/sub).mkdir(parents=True,exist_ok=True)
    changes={};refs={};rows=[];checks=[];toolchecks=[];motion=[];long_axle_conflicts=[]
    removed=[m+'_hook_axle' for m in ('HEAD','CHEST')]
    # Candidate dimensions are taken from the repository's M3 socket envelope;
    # the purchased head/socket dimensions and strength are not measured.
    for module,x in [('HEAD',132.),('CHEST',282.)]:
        name=module+'_upper_base';roof=load(name)
        old_axle=load(module+'_hook_axle');old_bounds=B.bounds(old_axle)
        assert np.allclose(old_bounds,[x-3,-33,85,x+3,-23,91],atol=1e-5)
        fill=B.cyly(x,-25,88,3.,2.)
        shaft_clearance=B.cyly(x,-25.1,88,1.6,2.2)
        counterbore=B.cyly(x,HEAD_SEAT,88,3.04,.5)
        new=unify(B.cut(B.fuse(roof,fill),shaft_clearance,counterbore))
        assert BRepCheck_Analyzer(new).IsValid() and B.n_solids(new)==1
        removed_volume=max(0.,B.volume(roof)-cv(roof,new))
        assert abs(removed_volume-cv(roof,counterbore))<EPS and removed_volume<1.
        assert max(abs(a-b) for a,b in zip(B.bounds(roof),B.bounds(new)))<1e-5
        delta=B.cut(new,roof)
        annulus=B.cut(fill,shaft_clearance)
        assert abs(B.volume(delta)-cv(delta,annulus))<EPS
        assert 12<B.volume(delta)<13
        bolt=B.fuse(B.cyly(x,AXLE_TIP,88,1.5,10),B.cyly(x,HEAD_SEAT,88,2.84,3))
        bolt_name=module+'_hook_axle_M3x10_SOCKET_REF'
        changes[name]=new;refs[bolt_name]=bolt
        # Annular flat seat must be fully solid for the nominal socket head.
        seat=B.cut(B.cyly(x,-25,88,2.84,1.6),B.cyly(x,-25.1,88,1.6,1.8))
        assert abs(B.volume(seat)-cv(seat,new))<EPS
        assert cv(bolt,new)<EPS
        nut=load(module+'_hook_nut');nb=B.bounds(nut)
        assert abs(nb[1]+32.9)<1e-5 and abs(nb[4]+31.1)<1e-5
        nut_span=min(HEAD_SEAT,nb[4])-max(AXLE_TIP,nb[1])
        short_span=max(0.,min(-23,nb[4])-max(-31,nb[1]))
        assert abs(nut_span-1.8)<1e-5 and short_span==0
        longer=B.fuse(B.cyly(x,-35,88,1.5,12),B.cyly(x,-23,88,2.84,3))
        centre_name=module+'_OEM_M2_centre_screw_envelope'
        centre=load(centre_name)
        long_overlap=cv(longer,centre)
        assert long_overlap>7 and long_overlap<7.1
        distance=BRepExtrema_DistShapeShape(bolt,centre);distance.Perform();assert distance.IsDone()
        long_axle_conflicts.append({'module':module,'other':centre_name,'M3x12_tip_y_mm':-35.,
                                   'centre_screw_max_y_mm':B.bounds(centre)[4],
                                   'intersection_mm3':long_overlap,
                                   'M3x10_nominal_centre_screw_clearance_mm':distance.Value()})
        rows.append({'module':module,'print_replacement':name,'bolt_reference':bolt_name,
                     'stationary_axle_axis_xz_mm':[x,88.],
                     'head_bearing_y_mm':HEAD_SEAT,'head_outer_y_mm':HEAD_OUTER,'tip_y_mm':AXLE_TIP,
                     'reference_head_diameter_mm':5.68,'reference_head_height_mm':3.,
                     'reference_counterbore_diameter_mm':6.08,'counterbore_recess_depth_mm':.4,
                     'restored_material_mm3':B.volume(delta),'removed_material_mm3':removed_volume,
                     'flat_seat_radial_area_mm2':math.pi*(2.84**2-1.6**2),
                     'original_ear_axial_thickness_mm':2.,'remaining_continuous_bearing_web_mm':1.6,
                     'missing_bearing_web_mm3':max(0.,B.volume(seat)-cv(seat,new)),
                     'nominal_nut_span_covered_mm':nut_span,
                     'tip_past_thin_nut_mm':nb[1]-AXLE_TIP,'M3x8_countersunk_nominal_nut_span_covered_mm':short_span,
                     'M3x8_countersunk_tip_gap_before_nut_mm':.1,
                     'physical_thread_engagement_qualified':False,
                     'unchanged_parts':[module+'_direct_hook',module+'_hook_sleeve',module+'_hook_nut',
                                        module+'_hook_washer_-31',module+'_hook_washer_-25.5']})
        # Rotating components retain their Y-axis pivot. Both test envelopes
        # are axisymmetric about that same axis, so the closed-pose intersection
        # is invariant under the whole nominal hook rotation; no angle sampling.
        moving=[n for n,q in meta.items() if q['module']==module and q['role'] in ['hook','servo_wheel','horn_fastener']]
        assert moving
        for moving_name in moving:
            moving_shape=load(moving_name)
            for label,shape in [('new_socket_bolt',bolt),('conservative_flat_seat_annulus',annulus)]:
                value=cv(shape,moving_shape);assert value<EPS,(label,moving_name,value)
                motion.append({'module':module,'envelope':label,'moving_part':moving_name,
                               'common_volume_mm3':value,'continuous_rotation_degrees':[0,-75],
                               'proof':'Axisymmetric envelope about unchanged hook Y axis; intersection invariant under rotation.'})
        # Continuous straight insertion from +Y. This is a shaft/head envelope,
        # not a claim about driver-handle or finger ergonomics.
        bolt_sweep=B.fuse(B.cyly(x,AXLE_TIP,88,1.5,40),B.cyly(x,HEAD_SEAT,88,2.84,33))
        driver=B.cyly(x,HEAD_OUTER+.01,88,2.,40-HEAD_OUTER-.01)
        for label,shape in [('bolt_insertion_30mm_from_positive_Y',bolt_sweep),('external_straight_driver_capacity_D4',driver)]:
            for other,q in meta.items():
                if other in removed:continue
                target=new if other==name else load(other) if overlaps(B.bounds(shape),q['bounds_mm']) else None
                if target is None:continue
                v=cv(shape,target);assert v<EPS,(label,other,v)
                toolchecks.append({'module':module,'operation':label,'other':other,'intersection_mm3':v})
        for label,shape in [('socket_bolt',bolt),('added_roof_material',delta)]:
            for other,q in meta.items():
                if other in removed or other==name:continue
                if overlaps(B.bounds(shape),q['bounds_mm']):
                    target=load(other)
                    assert B.n_solids(target)>0,'Nearby surface reference requires a separate surface proof'
                    v=cv(shape,target);assert v<EPS,(label,other,v)
                    checks.append({'module':module,'new_geometry':label,'other':other,'kind':q['kind'],'intersection_mm3':v})
    print('Hook geometry, current context and continuous pivot/access checks passed',flush=True)
    rejected_gate={}
    for module,direction in [('HEAD',-1),('ABDOMEN',1)]:
        for y,label in [(-43,'minusY'),(43,'plusY')]:
            original_bolt=load(f'{module}_gate_bearing_bolt_M3x20_{y}')
            b=B.bounds(original_bolt);z=(b[2]+b[5])/2
            seat=b[0]+3 if module=='HEAD' else b[3]-3
            lo,hi=sorted((seat,seat+10*direction))
            values={}
            for radius in (3.5,4.5):
                tube=B.cut(B.cylx(lo,y,z,radius,10),B.cylx(lo-.1,y,z,1.65,10.2))
                v=cv(tube,load(module+'_upper_base'));assert v>EPS
                values['OD'+str(int(radius*2))]=v
            rejected_gate[module+'_'+label]=values
    patch={'parent_printed_step_sha256':parent['source_step_sha256'],
           'parent_manifest_sha256':sha(PARENT/'manifest.json'),'replacements':{},'print_files':{},
           'replacement_metadata':{},'removed_parts':removed,'added_parts':{}}
    prints=[]
    for name,shape in changes.items():
        bp=OUT/'brep'/(name+'.brep');BRepTools.Write_s(shape,str(bp))
        bb=B.bounds(shape);printed=B.move(shape,*[-v for v in bb[:3]])
        sp=OUT/'stl'/(name+'.stl');check=write_stl(printed,sp)
        patch['replacements'][name]=str(bp.relative_to(OUT));patch['print_files'][name]=str(sp.relative_to(OUT))
        patch['replacement_metadata'][name]={'note':parent['parts'][name].get('note','')+
            ' Stationary hook axle right ear restored, then shallow diameter6.08 counterbore0.4 to seatY-23.4 for owned M3x10 socket bolt. Original diameter3.2 bore axis, hook, sleeve, washers and thin nut remain; tipY-33.4, nominal protrusion0.5, remaining bearing web1.6. Physical fit/preload unqualified.'}
        prints.append({'name':name,'STL':check,'print_translation_mm':[-v for v in bb[:3]],'supports_review_required':True})
    for name,shape in refs.items():
        path=OUT/'references'/(name+'.brep');BRepTools.Write_s(shape,str(path))
        patch['added_parts'][name]={'file':str(path.relative_to(OUT)),'kind':'HARDWARE_REF','role':'hook_axle',
            'module':name.split('_')[0],'note':'Owned M3x10 socket candidate; shank10 excludes head. Design headD5.68/H3, seatY-23.4,tipY-33.4,protrusion0.5,OEM centre-screw nominal clearance0.6. Actual head, socket, thread lead and thin-nut preload unqualified.'}
    # A source-faithful small paired-ear trial retains both stationary supports.
    coupon=unify(B.common(changes['HEAD_upper_base'],B.box(124,140,-40,-16,63.9,96.1)))
    assert B.n_solids(coupon)==1
    cp=OUT/'brep/HOOK_SOCKET_AXLE_TRIAL.brep';BRepTools.Write_s(coupon,str(cp))
    cb=B.bounds(coupon);coupon_print=B.move(coupon,*[-v for v in cb[:3]])
    coupon_check=write_stl(coupon_print,OUT/'stl/HOOK_SOCKET_AXLE_TRIAL.stl')
    assembly={**changes,**refs}
    step=OUT/'HOOK_SOCKET_STOCK_REVIEW.step';B.export_step(step,assembly,'HOOK_SOCKET_STOCK_REVIEW')
    back=read_parts(step);assert {q['name'] for q in back}==set(assembly)
    for q in back:
        s=assembly[q['name']];assert q['valid']
        assert max(abs(a-b) for a,b in zip(B.bounds(s),q['bounds']))<1e-5
        assert abs(B.volume(s)-q['volume'])<EPS
    report={'all_scoped_checks_pass':True,'manufacturing_release':False,'physical_fit_pass':False,
            'generator_sha256':sha(Path(__file__)),'source_files_sha256':hashes,
            'parent_printed_step_sha256':parent['source_step_sha256'],'parent_manifest_sha256':sha(PARENT/'manifest.json'),
            'joints':rows,'context_checks':checks,'continuous_hook_motion_checks':motion,
            'continuous_external_access_checks':toolchecks,'prints':prints,
            'coupon':{'source':'HEAD_upper_base modified BREP','crop_bounds_box_mm':[124,140,-40,-16,63.9,96.1],
                      'STL':coupon_check,'full_assembly_or_load_qualification':False},
            'STEP_roundtrip':{'parts':len(back),'all_valid':True,'bounds_volumes_match':True,'sha256':sha(step)},
            'inventory_change':{'M3x10_socket_ordered':5,'M3x10_socket_hook_axles_used_in_CAD':2,
                                'M3x10_socket_remaining_if_trial_passes':3,
                                'M3x10_countersunk_replaced_by_owned_socket_in_CAD':2,
                                'physical_hook_axle_fastener_shortage_resolved':False,
                                'socket10_thread_end_trial_required':True,
                                'M3x20_shortage_remaining':3,'M3x8_countersunk_remaining_after_columns':2,
                                'thin_nuts_washers_metal_sleeves_retained':True},
            'selected_hook_axle_screw':{'thread':'M3','length_mm':10,'head':'socket','required':2,
                                       'ordered_quantity':5,'already_allocated_elsewhere':0,
                                       'selection_status':'CAD_FIT_CANDIDATE_ONLY_THREAD_END_UNQUALIFIED'},
            'rejected_options':[
                {'option':'Three M3x30 instead of gate-bearing M3x20 with 10mm external tubular supports',
                 'status':'REJECTED_NOT_EXPORTED','candidate_bore_mm':3.3,'outer_diameters_tested_mm':[7,9],
                 'upper_roof_intersection_mm3':rejected_gate,
                 'decision':'All four positions collide with the frozen roof. Additional roof slots were not adopted; retain M3x20 and buy the missing three. No long screw inserted unchanged.'},
                {'option':'Two remaining M3x8 countersunk screws as hook axles',
                 'status':'REJECTED_NO_NUT_ENGAGEMENT','unchanged_head_plane_Y_mm':-23,'tip_Y_mm':-31,
                 'thin_nut_Y_span_mm':[-32.9,-31.1],'tip_gap_before_nut_mm':.1,'nominal_engagement_mm':0,
                 'decision':'Keeping the sleeve, washers and supports leaves no thread overlap; not adopted.'},
                {'option':'Owned M3x12 socket screws at the unchanged hook axle seat',
                 'status':'REJECTED_NOMINAL_CENTRE_SCREW_COLLISION','checks':long_axle_conflicts,
                 'decision':'TipY-35 overlaps the OEM centre-screw envelope endingY-34. No wheel/servo relocation or unverified centre-screw shortening is adopted.'}],
            'limitations':['Supplier bodies remain nominal A076-B/Pi5/current-parent envelopes, not exact received-part fit certification.',
                           'Socket headD5.68/H3, diameter3 shank and diameter3.2 bore are design references; actual purchased head/socket/print shrink remain unmeasured.',
                           'Nominal thin-nut span1.8 is retained; a0.4mm shallow counterbore improves tip protrusion0.1 to0.5mm while leaving1.6mm continuous support and nominal centre-screw clearance0.6mm. Incomplete end threads, strength and actual preload are NOT qualified.',
                           'Metal sleeves, washers and thin nuts remain mandatory and are not replaced by plastic or removed.',
                           'The original nut insertion difficulty and all other servo interfaces remain unchanged.',
                           'Continuous hook proof uses rotational invariance of conservative axisymmetric bolt/seat envelopes; it is not a full independent robot motion audit.',
                           'External diameter4 driver and bolt insertion sweeps do not qualify the actual socket recess, tool handle, hand access or final torque.',
                           'No force, fatigue, creep, practical assembly, powered operation or final manufacturing approval.']}
    for p,h in hashes.items():assert sha(ROOT/p)==h,'Input changed: '+p
    for name,data in [('replacements.json',patch),('verification.json',report)]:
        (OUT/name).write_text(json.dumps(data,indent=2)+'\n')
    files=sorted(p for p in OUT.rglob('*') if p.is_file() and p.name!='manifest.json')
    (OUT/'manifest.json').write_text(json.dumps({'generator_sha256':sha(Path(__file__)),
        'manufacturing_release':False,'physical_fit_pass':False,
        'files':[{'file':str(p.relative_to(OUT)),'sha256':sha(p)} for p in files]},indent=2)+'\n')
    print('Frozen hook-socket candidate exported; no production changes.',flush=True)


if __name__=='__main__':main()
