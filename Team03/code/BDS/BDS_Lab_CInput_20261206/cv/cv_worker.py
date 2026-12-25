"""Separate GPU process: RTMPose/BaseballCV -> cached full observations and clip-level packets."""
from pathlib import Path
from dataclasses import asdict
import argparse
import hashlib
import json
import math
import time
import traceback
import numpy as np
from seed_tools import read_jsonl, write_jsonl, write_json, sha256
from cv_engine import PitcherCVEngine, CVConfig, serialize_keypoints, foot_rubber_evidence, draw_observations
from measurements import measure, select_anchors, compact_measurements


def atomic_json(path,value):
    p=Path(path);p.parent.mkdir(parents=True,exist_ok=True)
    tmp=p.with_suffix('.partial.json');write_json(tmp,value);tmp.replace(p)


def clip_source_signature(row,root):
    if row['visual']['kind']=='video':return sha256(root/row['visual']['path'])
    h=hashlib.sha256()
    for f in row['visual']['frames']:
        h.update(str(f['source_frame_index']).encode());h.update(sha256(root/f['image']).encode())
    h.update(sha256(root/row['provided_annotations']).encode())
    return h.hexdigest()


def studio_rows(engine,row,root):
    """Use supplied single-person boxes, never supplied keypoints, to run the same RTMPose."""
    cv2=engine.cv2;annotations=read_jsonl(root/row['provided_annotations'])
    assert len(annotations)==len(row['visual']['frames'])
    for f,a in zip(row['visual']['frames'],annotations):
        image=cv2.imread(str(root/f['image']))
        if image is None:raise ValueError('Cannot decode studio frame')
        h,w=image.shape[:2];boxes=a['provided_person_boxes']
        if len(boxes)!=1:raise ValueError('Studio sequence requires exactly one provided person box')
        xy,score=engine.pose(image,bboxes=boxes)
        if len(xy)!=1:raise ValueError('Expected one RTMPose output')
        pitcher=dict(bbox=boxes[0],confidence=1.,track_id=1,role='single_studio_pitcher',
            identity_verified=False,keypoints=serialize_keypoints(xy[0],score[0],engine.keypoint_names,w,h,engine.config.keypoint_conf))
        yield dict(source_frame_index_zero_based=f['source_frame_index']-1,timestamp_s=None,
            scene_id=0,scene_change_suspected=False,pitcher=pitcher,
            pitcher_selection_method='provided_person_box_RTMPose_predicted_points',
            pose_people_count=1,ball_detections=[],rubber_detections=[],glove_detections=[],
            foot_rubber=foot_rubber_evidence(pitcher,[],engine.config),
            frame_width=w,frame_height=h,source_image=f['image'],
            timestamp_basis='unknown_FPS_source_frame_order_only')


def video_rows(engine,row,root,roi):
    cv2=engine.cv2;cap=cv2.VideoCapture(str(root/row['visual']['path']))
    if not cap.isOpened():raise ValueError('Cannot decode video '+row['id'])
    fps=float(cap.get(cv2.CAP_PROP_FPS))
    if not math.isfinite(fps) or fps<=0:raise ValueError('Invalid encoded FPS')
    engine.reset();index=0;previous=-1.
    try:
        while True:
            ok,frame=cap.read()
            if not ok:break
            pts=float(cap.get(cv2.CAP_PROP_POS_MSEC))/1000
            timestamp=pts if math.isfinite(pts) and pts>previous else index/fps
            if timestamp<=previous:timestamp=previous+1/fps
            result=engine.step(frame,index,timestamp,roi=roi)
            result.update(frame_width=frame.shape[1],frame_height=frame.shape[0],encoded_fps=fps,
                          timestamp_basis='encoded_video_timeline_not_verified_real_time')
            yield result
            index+=1;previous=timestamp
            if index%600==0:print(row['id'],index,'frames',flush=True)
    finally:cap.release()


def get_frames(row,root,indices,observations,cv2):
    if row['visual']['kind']=='image_sequence':
        return {i:cv2.imread(str(root/observations[i]['source_image'])) for i in indices}
    wanted={observations[i]['source_frame_index_zero_based']:i for i in indices}
    cap=cv2.VideoCapture(str(root/row['visual']['path']));out={};frame_no=0
    try:
        while wanted:
            ok,frame=cap.read()
            if not ok:break
            if frame_no in wanted:out[wanted.pop(frame_no)]=frame
            frame_no+=1
    finally:cap.release()
    if wanted:raise ValueError('Missing exact video frames')
    return out


def crop(frame,box,foot=False):
    h,w=frame.shape[:2];x1,y1,x2,y2=map(float,box);height=y2-y1;width=x2-x1
    if foot:
        bounds=[x1-.30*height,y1+.55*height,x2+.30*height,y2+.12*height]
    else:
        bounds=[x1-.20*height,y1-.10*height,x2+.20*height,y2+.10*height]
    a,b,c,d=[int(v) for v in bounds];a=max(0,a);b=max(0,b);c=min(w,c);d=min(h,d)
    if c<=a or d<=b:raise ValueError('Invalid crop')
    return frame[b:d,a:c], [a,b,c,d]


def process_one(engine,row,root,cache,settings,code_fingerprint):
    cv2=engine.cv2;sid=row['id'];folder=cache/sid;folder.mkdir(parents=True,exist_ok=True)
    signature=clip_source_signature(row,root)
    roi=settings.get('rois',{}).get(sid);pivot=settings.get('pivot_sides',{}).get(sid)
    key=dict(source_signature=signature,code_fingerprint=code_fingerprint,cv_config=asdict(engine.config),
        measurement_config=settings['measurements'],roi=roi,pivot_side=pivot,
        models={k:sha256(v) for k,v in engine.paths.items()},pose_kind=engine.config.pose_kind)
    keyhash=hashlib.sha256(json.dumps(key,sort_keys=True).encode()).hexdigest()
    receipt=folder/'complete.json'
    if receipt.is_file():
        old=json.loads(receipt.read_text(encoding='utf-8'))
        if old['keyhash']!=keyhash:raise ValueError('Cache configuration changed; use a new CACHE_TAG')
        for rel,digest in old['outputs'].items():
            if sha256(cache/rel)!=digest:raise ValueError('Cached result corrupted: '+rel)
        return json.loads((folder/'packet.json').read_text(encoding='utf-8'))
    observations=[];partial=folder/'observations.partial.jsonl'
    iterator=studio_rows(engine,row,root) if row['visual']['kind']=='image_sequence' else video_rows(engine,row,root,roi)
    t0=time.perf_counter()
    with partial.open('w',encoding='utf-8') as f:
        for r in iterator:
            observations.append(r);f.write(json.dumps(r,ensure_ascii=False,allow_nan=False)+'\n')
    if not observations:raise ValueError('Empty decoded input')
    partial.replace(folder/'observations.jsonl')
    measured=measure(observations,settings['measurements'],pivot)
    anchors=select_anchors(observations,measured,settings['measurements']['anchor_count'])
    write_json(folder/'measurements.json',measured)
    frames=get_frames(row,root,[i for i,_ in anchors],observations,cv2)
    images=[]
    for n,(i,why) in enumerate(anchors):
        frame=frames[i];im,box=crop(frame,observations[i]['pitcher']['bbox'])
        rel=f'{sid}/images/anchor_{n:02d}.jpg';path=cache/rel;path.parent.mkdir(parents=True,exist_ok=True)
        if not cv2.imwrite(str(path),im,[cv2.IMWRITE_JPEG_QUALITY,90]):raise IOError(path)
        images.append(dict(path=rel,frame=observations[i]['source_frame_index_zero_based'],
                           time_s=observations[i].get('timestamp_s'),view='pitcher_crop',crop_xyxy=box,selection_reason=why))
    # One additional foot crop: choose the first observed low-motion transition, otherwise first anchor.
    foot_i=next((i for i,why in anchors if 'low-motion' in why),anchors[0][0])
    im,box=crop(frames[foot_i],observations[foot_i]['pitcher']['bbox'],foot=True)
    rel=f'{sid}/images/feet.jpg'
    if not cv2.imwrite(str(cache/rel),im,[cv2.IMWRITE_JPEG_QUALITY,90]):raise IOError(cache/rel)
    images.append(dict(path=rel,frame=observations[foot_i]['source_frame_index_zero_based'],
                       time_s=observations[foot_i].get('timestamp_s'),view='feet_crop',crop_xyxy=box))
    try:
        cv2.imwrite(str(folder/'debug_pose.jpg'),draw_observations(frames[anchors[0][0]].copy(),observations[anchors[0][0]]))
    except (KeyError,TypeError):
        pass
    packet=dict(id=sid,source_signature=signature,images=images,
        measurements=compact_measurements(observations,measured,anchors),
        input_scope='whole_video_or_sequence_one_label_not_per_window',
        temporal_coverage_verified=False,selection_uses_ground_truth_class=False,
        metadata=dict(pose_frames=sum(bool(r.get('pitcher')) for r in observations),
            all_frames=len(observations),seconds_processing=time.perf_counter()-t0,
            box_source='provided_single_person_box' if row['visual']['kind']=='image_sequence' else 'BaseballCV_PHC_ByteTrack',
            pose_source='RTMPose_Halpe26_prediction',audio_used=False))
    write_json(folder/'packet.json',packet)
    outputs={p.relative_to(cache).as_posix():sha256(p) for p in folder.rglob('*') if p.is_file() and p.name!='complete.json'}
    atomic_json(receipt,dict(keyhash=keyhash,key=key,outputs=outputs))
    return packet


def run(config_path):
    cfg=json.loads(Path(config_path).read_text(encoding='utf-8'))
    root=Path(cfg['data_root']);cache=Path(cfg['cache_root']);cache.mkdir(parents=True,exist_ok=True)
    rows=read_jsonl(cfg['effective_manifest']);selected=[r for r in rows if r['id'] in cfg['selected_ids']]
    assert len(selected)==len(set(cfg['selected_ids']))
    # Deliberately remove targets before any visual or numeric observation function sees a sample.
    clean=[{k:r[k] for k in ['id','visual','provided_annotations'] if k in r} for r in selected]
    code_fingerprint=hashlib.sha256(b''.join(Path(__file__).with_name(n).read_bytes() for n in ['cv_worker.py','cv_engine.py','measurements.py'])).hexdigest()
    engine=PitcherCVEngine(cfg['model_cache'],CVConfig(**cfg.get('cv_config',{})))
    packets=[];failures=[]
    for n,row in enumerate(clean,1):
        print(f'[{n}/{len(clean)}] {row["id"]}',flush=True)
        try:packets.append(process_one(engine,row,root,cache,cfg,code_fingerprint))
        except Exception as e:
            failures.append(dict(id=row['id'],error=str(e),traceback=traceback.format_exc()));print('FAILED',row['id'],str(e),flush=True)
        atomic_json(Path(cfg['run_dir'])/'cv_report.json',dict(done=len(packets),requested=len(clean),failures=failures))
    atomic_json(Path(cfg['run_dir'])/'packets.json',packets)
    if failures:raise RuntimeError('CV failed for some samples. Inspect cv_report.json, fix ROIs/settings and rerun; no silent label-dependent dropping.')


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--config',required=True);args=ap.parse_args();run(args.config)
