"""Package the CURRENT seven fit parts, with exact 3MF readback and no slicing.

The motor trial must be cropped from the latest rail and include the full nut
loader path. The old small P1 motor crop is deliberately not accepted here.
"""
from pathlib import Path
import argparse
import hashlib
import itertools
import json
import shutil
import zipfile
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import build_arrival_layouts as layout

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / 'hardware/print/easy-assembly-trials'
CAD = ROOT / 'hardware/cad/prototypes'
LABELS = {
    '01_motor_mount_current': '모터 받침 · 최신 하판에서 추출',
    '02_motor_cap': '모터 출력 캡',
    '03_motor_nut_loader': '모터 너트 삽입 도구',
    '04_column_lower': '기둥 하부 · 너트를 아래에서 삽입',
    '05_column_upper_socket': '기둥 상부 · 소켓머리',
    '06_column_upper_servo_side': '기둥 상부 · 서보 옆 특수 위치',
    '07_column_upper_countersunk': '기둥 상부 · 배터리 아래 접시머리',
}


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def preview(path, module, number, count, rows, meshes):
    font_path = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    font = ImageFont.truetype(font_path, 23)
    heading = ImageFont.truetype(font_path, 31)
    im = Image.new('RGB', (1200, 1390), 'white')
    draw = ImageDraw.Draw(im)
    left, top, scale = 150, 115, 4.0
    def xy(v): return left+float(v[0])*scale, top+(220-float(v[1]))*scale
    draw.text((60, 24), '현재 조립 후보용 맞춤 시험품 7개', font=heading, fill='#20313d')
    draw.text((60, 70), '220 × 220 mm 일반 배치 · 100% · 미슬라이싱 3MF', font=font, fill='#425366')
    draw.rectangle([xy((0,220)),xy((220,0))], outline='#425366', width=2)
    for tick in range(20,220,20):
        draw.line([xy((tick,0)),xy((tick,220))], fill='#edf0f2')
        draw.line([xy((0,tick)),xy((220,tick))], fill='#edf0f2')
    colors=['#8cb8d1','#e3bd80','#a1c8b4','#b3a1c9','#b3a1c9','#b3a1c9','#b3a1c9']
    for row in rows:
        ident=int(row['name'][:2]);name=row['name']
        for tri in meshes[name]:draw.polygon([xy(v) for v in tri],fill=colors[ident-1])
        lo,hi=row['bounds_mm'];p=xy((lo[0],hi[1]))
        draw.rectangle([xy((lo[0],hi[1])),xy((hi[0],lo[1]))],outline='#607383')
        draw.rectangle([(p[0],p[1]-31),(p[0]+35,p[1]-1)], fill='white')
        draw.text((p[0]+1,p[1]-32),f'{ident:02}',font=font,fill='#20313d')
    for i,(name,label) in enumerate(LABELS.items()):
        draw.text((70,1035+i*40),name[:2]+'  '+label,font=font,fill='#20313d')
    draw.text((70,1330),'부품 간격 10 mm · 프린터 설정·서포트·브림·G-code 없음',font=font,fill='#795820')
    im.save(path)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--motor-trial',type=Path,required=True)
    args=parser.parse_args()
    OUT.mkdir(parents=True,exist_ok=True)
    motor=args.motor_trial.resolve()
    assert motor.is_file() and 'motor-can-clamp-p1' not in str(motor)
    files={
        '01_motor_mount_current':motor,
        '02_motor_cap':CAD/'easy-assembly-candidate/stl/HEAD_motor_cap_1.stl',
        '03_motor_nut_loader':CAD/'easy-column-motor/stl/MOTOR_NUT_LOADER_TOOL.stl',
        '04_column_lower':CAD/'easy-column-motor/stl/EASY_LOWER_JOINT_TRIAL.stl',
        '05_column_upper_socket':CAD/'easy-column-motor/stl/EASY_UPPER_SHALLOW_TRIAL.stl',
        '06_column_upper_servo_side':CAD/'easy-column-motor/stl/EASY_UPPER_SERVO_ADJACENT_TRIAL.stl',
        '07_column_upper_countersunk':CAD/'easy-column-motor/stl/EASY_UPPER_CSK_BATTERY_TRIAL.stl',
    }
    audit_path=OUT/'audit-test-representativeness.json'
    proof=json.loads(audit_path.read_text())
    assert proof['nominal_representativeness_pass'] is True and proof['physical_fit_pass'] is False
    audit_hash=sha(audit_path)
    assert all(sha(ROOT/'hardware'/p)==h for p,h in proof['source_sha256'].items())
    assert (ROOT/'hardware'/proof['recommended_motor_trial_file']).resolve()==motor
    assert sha(motor)==proof['recommended_motor_trial_sha256']
    assert proof['candidate_step_sha256']==json.loads((CAD/'easy-assembly-candidate/model-index.json').read_text())['source_step_sha256']
    ids=['motor_mount','motor_cap','motor_loader','column_lower','column_upper_socket','column_upper_servo_adjacent','column_upper_countersunk']
    audited={q['trial_id']:q for q in proof['trials']}
    assert len(audited)==7
    for ident,path in zip(ids,files.values()):assert sha(path)==audited[ident]['source_stl_sha256']
    source_hashes={str(p.relative_to(ROOT)):sha(p) for p in files.values()}
    sources={}
    for name,path in files.items():
        dest=OUT/(name+'.stl');shutil.copyfile(path,dest)
        assert sha(dest)==sha(path)
        tri=layout.read_stl(dest);check=layout.topology(tri)
        assert check['watertight'] and check['consistent_winding'] and check['connected_boundary_components']==1
        assert check['boundary_edges']==check['nonmanifold_edges']==0 and check['signed_volume_mm3']>0
        assert abs(tri.min(axis=(0,1))[2])<1e-5
        sources[name]={'path':dest,'sha256':sha(dest),'module':'EASY_ASSEMBLY_TRIALS',
                       'triangles':tri,'rotation':np.eye(3),'orientation':'Keep source part print orientation; in-plane packing only.',
                       'already_oriented':True,'input_topology':check,'mesh_status':{'status':'single_closed_boundary','mesh_defect_preserved':False},
                       'mesh_repaired':False,'geometry_changed':False,
                       'size_mm':(tri.max(axis=(0,1))-tri.min(axis=(0,1))).tolist()}
    layout.OUT=OUT;layout.GAP=10.;layout.EDGE=10.;layout.make_preview=preview
    rectangles=[(n,*q['size_mm'][:2]) for n,q in sources.items()]
    best=None
    for order in itertools.permutations(rectangles):
        packed=layout.pack_order(order)
        if packed is None:continue
        lows=np.array([p['xy_mm'] for p in packed]);highs=[]
        for p in packed:
            size=sources[p['name']]['size_mm'][:2]
            if p['rotate_z_90']:size=size[::-1]
            highs.append(np.array(p['xy_mm'])+size)
        low=lows.min(axis=0);high=np.array(highs).max(axis=0);extent=high-low
        score=(float(extent.prod()),float(extent.max()))
        if best is None or score<best[0]:best=(score,packed,low,high)
    assert best is not None
    _,packed,low,high=best
    shift=(220-(high-low))/2-low
    for p in packed:p['xy_mm']=(np.array(p['xy_mm'])+shift).tolist()
    plate=layout.write_plate('EASY_ASSEMBLY_TRIALS',1,1,packed,sources)
    old=OUT/plate['file'];dest=OUT/'MASCOT_EASY_ASSEMBLY_TRIALS_7_220mm.3mf';old.replace(dest)
    plate['file']=dest.name
    requirements=['README.md','audit-test-representativeness.json','test-results-template.json']
    assert all((OUT/p).is_file() for p in requirements),requirements
    report={'units':'mm','scale':1,'total_parts':7,'plate_mm':[220,220],'occupied_footprint_mm':(high-low).tolist(),
            'maximum_height_mm':max(p['size_mm'][2] for p in sources.values()),'minimum_part_gap_mm':10,
            'edge_margin_mm':10,'sliced':False,'printer_profile':None,'supports_generated':False,
            'physical_fit_pass':False,'manufacturing_release':False,'final_qualified':False,
            'generator_sha256':sha(Path(__file__)),'layout_helper_sha256':sha(Path(layout.__file__)),
            'source_sha256':source_hashes,'source_representativeness_audit_sha256':sha(OUT/'audit-test-representativeness.json'),
            'checks':{'raw_stl_closed_and_oriented':True,'scale_is_one':True,'three_mf_readback_exact':True,'geometry_not_repaired':True},
            'plate':plate}
    (OUT/'layout-checks.json').write_text(json.dumps(report,indent=2)+'\n')
    payload=[OUT/(n+'.stl') for n in files]+[dest,OUT/plate['preview'],OUT/'layout-checks.json']+[OUT/p for p in requirements]
    manifest={'manufacturing_release':False,'physical_fit_pass':False,'final_qualified':False,
              'purpose':'Current seven-part, powerless mechanical fit trial. Not final robot print release.',
              'files':[{'file':p.name,'sha256':sha(p)} for p in payload],
              'sources':[{'trial_file':n+'.stl','source':str(p.relative_to(ROOT)),'sha256':sha(p)} for n,p in files.items()]}
    (OUT/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    payload.append(OUT/'manifest.json')
    archive=OUT/'MASCOT_EASY_ASSEMBLY_TRIALS_7.zip'
    with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as z:
        for p in payload:z.write(p,p.name)
    with zipfile.ZipFile(archive) as z:
        assert z.testzip() is None and set(z.namelist())=={p.name for p in payload}
        assert all(hashlib.sha256(z.read(p.name)).hexdigest()==sha(p) for p in payload)
    assert all(sha(ROOT/p)==h for p,h in source_hashes.items())
    assert sha(audit_path)==audit_hash
    print(json.dumps({'archive':str(archive),'sha256':sha(archive),'parts':7,'occupied_footprint_mm':(high-low).tolist(),'all_archive_bytes_verified':True}))


if __name__=='__main__':main()
