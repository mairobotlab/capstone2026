"""Create a new analysis job from verified, immutable copies of an old cache."""
import hashlib
import json
import math
import re
import shutil
import time
import uuid
from pathlib import Path

VERSION='verified_observation_reuse_v1'
MEDIA='data/media/clip.mp4'
OBS='cv_cache/clip/observations.jsonl'


def digest(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for chunk in iter(lambda:f.read(1<<20),b''):h.update(chunk)
    return h.hexdigest()


def read(path):return json.loads(Path(path).read_text(encoding='utf-8'))


def write(path,data):
    Path(path).write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')


def child(root,jid):
    if not re.fullmatch(r'[A-Za-z0-9_-]+',jid):raise ValueError('Invalid job ID')
    p=(Path(root)/jid).resolve()
    if p.parent!=Path(root).resolve():raise ValueError('Job path leaves jobs directory')
    return p


def validate_source(job):
    import cv2
    job=Path(job);state=read(job/'status.json')
    if state.get('state') not in ('done','error'):raise ValueError('진행 중인 작업은 재분석할 수 없습니다')
    hashes={rel:digest(job/rel) for rel in (MEDIA,OBS)}
    receipt=job/'reuse_receipt.json'
    if receipt.exists():
        if read(receipt)['files']!=hashes:raise ValueError('재사용 원본 해시가 바뀌었습니다')
    else:
        complete=job/'packets/clip/C_complete.json'
        if not complete.exists():raise ValueError('영상과 관절의 연결을 확인할 C_complete.json이 없습니다')
        key=read(complete)['key']
        if key.get('source_signature')!=hashes[MEDIA] or key.get('observations_sha256')!=hashes[OBS]:
            raise ValueError('영상/관절이 기존 입력 생성 기록과 일치하지 않습니다')
    rows=[json.loads(line) for line in (job/OBS).read_text(encoding='utf-8').splitlines() if line.strip()]
    cap=cv2.VideoCapture(str(job/MEDIA))
    try:
        if not cap.isOpened():raise ValueError('캐시의 준비 영상을 열 수 없습니다')
        n=int(cap.get(cv2.CAP_PROP_FRAME_COUNT));fps=float(cap.get(cv2.CAP_PROP_FPS))
        width=int(cap.get(cv2.CAP_PROP_FRAME_WIDTH));height=int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    finally:cap.release()
    if not math.isfinite(fps) or fps<=0 or len(rows)!=n or n<12:raise ValueError('전체 프레임 관절 캐시가 완성되지 않았거나 FPS가 없습니다')
    if sum(bool(r.get('pitcher')) for r in rows)<12:raise ValueError('투수 관측이 너무 적습니다')
    previous=-1.
    for i,r in enumerate(rows):
        t=r.get('timestamp_s')
        if r.get('source_frame_index_zero_based')!=i or not isinstance(t,(int,float)) or not math.isfinite(t) or t<=previous:
            raise ValueError('관절 프레임 순서/타임스탬프가 잘못되었습니다')
        if r.get('frame_width',width)!=width or r.get('frame_height',height)!=height:raise ValueError('영상과 관절 좌표 해상도가 다릅니다')
        previous=t
    return state,hashes,dict(frames=n,fps=fps,width=width,height=height,seconds=n/fps)


def create(jobs,source_id,model_id):
    source=child(jobs,source_id);state,hashes,video=validate_source(source)
    jid=time.strftime('%m%d_%H%M%S')+'_reuse_'+uuid.uuid4().hex[:6];target=child(jobs,jid);target.mkdir()
    for rel in (MEDIA,OBS,'cv_cache/clip/metadata.json','preview.jpg'):
        src=source/rel
        if src.is_file():
            dst=target/rel;dst.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(src,dst)
    if any(digest(target/rel)!=h for rel,h in hashes.items()):raise ValueError('재사용 복사 검증 실패')
    write(target/'reuse_receipt.json',dict(version=VERSION,source_job=source_id,files=hashes,cv_inference_repeated=False))
    options=dict(state['options']);options['model']=model_id
    new=dict(id=jid,state='queued',stage='prepare',created=time.time(),updated=time.time(),
        filename=state.get('filename',source_id),input_name='data/media/clip.mp4',options=options,
        video=video,reuse_observations=True,reused_from=source_id)
    write(target/'status.json',new)
    return jid


def verify(job):
    job=Path(job);receipt=read(job/'reuse_receipt.json')
    if receipt.get('version')!=VERSION:raise ValueError('Unknown cache reuse receipt')
    if set(receipt['files'])!={MEDIA,OBS}:raise ValueError('Invalid cache receipt paths')
    for rel,h in receipt['files'].items():
        if digest(job/rel)!=h:raise ValueError('재사용 영상/관절이 변경되었습니다: '+rel)
    return receipt
