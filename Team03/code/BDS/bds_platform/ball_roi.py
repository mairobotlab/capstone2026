"""Extra ball-only inference on pitcher hand crops; no new weights/training."""
import math
import time
import hashlib
import json
from pathlib import Path

VERSION='hand_crop_ball_v1'
DEFAULTS=dict(enabled=True,imgsz=640,confidence=.25,crop_body_height=.40,min_crop_pixels=96,
              max_crops=3,max_ball_body_height=.08,nms_iou=.35)


def iou(a,b):
    area=max(0,min(a[2],b[2])-max(a[0],b[0]))*max(0,min(a[3],b[3])-max(a[1],b[1]))
    return area/max((a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-area,1e-9)


def crops(row,width,height,cfg):
    p=row.get('pitcher')
    if not p:return []
    x0,y0,x1,y1=p['bbox'];h=y1-y0
    if h<=1:return []
    centers=[]
    for k in p.get('keypoints',[]):
        xy=k.get('xy_pixels')
        if k['name'] in ('left_wrist','right_wrist') and k.get('observed') and k.get('confidence',0)>=.35 and xy and all(math.isfinite(x) for x in xy):
            if x0-.2*h<=xy[0]<=x1+.2*h and y0-.1*h<=xy[1]<=y1+.1*h:centers.append((xy,k['name']))
    for g in row.get('glove_detections') or []:
        b=g['bbox'];c=[(b[0]+b[2])/2,(b[1]+b[3])/2]
        if g.get('confidence',0)>=.35 and x0<=c[0]<=x1 and y0<=c[1]<=y1:centers.append((c,'glove'))
    side=max(cfg['min_crop_pixels'],h*cfg['crop_body_height']);regions=[]
    for c,source in centers:
        b=[max(0,int(c[0]-side/2)),max(0,int(c[1]-side/2)),min(width,int(c[0]+side/2)),min(height,int(c[1]+side/2))]
        if min(b[2]-b[0],b[3]-b[1])<16:continue
        # Keep a nearby glove centered in the wrist crop; avoid redundant passes.
        if any(iou(b,r['bbox'])>.55 for r in regions):continue
        regions.append(dict(bbox=b,center_source=source))
        if len(regions)>=cfg['max_crops']:break
    return regions


def merge_detections(full,extra,threshold):
    candidates=[{**d,'detection_source':d.get('detection_source','full_frame')} for d in full]+extra
    keep=[]
    for d in sorted(candidates,key=lambda d:d['confidence'],reverse=True):
        if not any(iou(d['bbox'],q['bbox'])>=threshold for q in keep):keep.append(d)
    return keep


def refine(engine,frame,row,config=None):
    cfg={**DEFAULTS,**(config or {})}
    if not cfg['enabled']:return row
    started=time.perf_counter();H,W=frame.shape[:2];regions=crops(row,W,H,cfg)
    extra=[];p=row.get('pitcher');h=p['bbox'][3]-p['bbox'][1] if p else 1
    for r in regions:
        x0,y0,x1,y1=r['bbox']
        # The same loaded BaseballCV model sees a hand crop at higher pixel scale.
        results=engine.objects.predict(frame[y0:y1,x0:x1],classes=[engine.ball_class],
            conf=cfg['confidence'],imgsz=cfg['imgsz'],device=engine.config.device,verbose=False)
        for d in engine.unpack_detections(results[0]):
            a,b,c,e=d['bbox'];bw=c-a;bh=e-b
            if bw<=0 or bh<=0 or max(bw,bh)/h>cfg['max_ball_body_height'] or max(bw,bh)/min(bw,bh)>3:continue
            # Reject detections truncated at a crop boundary.
            if min(a,b)<1 or c>=x1-x0-1 or e>=y1-y0-1:continue
            box=[max(0,a+x0),max(0,b+y0),min(W,c+x0),min(H,e+y0)]
            extra.append({**d,'bbox':box,'detection_source':'hand_roi','roi_bbox':r['bbox']})
    original=row.get('ball_detections') or []
    row['ball_detections_full_frame']=original
    row['ball_detections']=merge_detections(original,extra,cfg['nms_iou'])
    engine.synchronize()
    elapsed=1000*(time.perf_counter()-started)
    row['ball_refinement']=dict(version=VERSION,config=cfg,crops=regions,roi_candidate_count=len(extra),
        full_frame_candidate_count=len(original),merged_candidate_count=len(row['ball_detections']),
        hidden_ball_inferred=False)
    timing=row.setdefault('timing_ms',{});timing['hand_ball_refine']=elapsed
    timing['cv_total']=timing.get('cv_total',0)+elapsed
    return row


def install(engine_module,config=None):
    cls=engine_module.PitcherCVEngine
    if getattr(cls,'_hand_ball_installed',False):return
    old=cls.step
    def step(self,frame,*args,**kwargs):
        row=old(self,frame,*args,**kwargs)
        return refine(self,frame,row,config)
    cls.step=step;cls._hand_ball_installed=True


def install_worker_cache(worker, wrapper_path, config=None):
    """Invalidate CV cache if crop settings/wrapper implementation changes."""
    old=worker.process_one
    extension=Path(__file__).read_bytes()+Path(wrapper_path).read_bytes()+json.dumps({**DEFAULTS,**(config or {})},sort_keys=True).encode()
    def process_one(engine,row,root,cache,settings,code_fingerprint):
        fingerprint=hashlib.sha256(code_fingerprint.encode()+extension).hexdigest()
        return old(engine,row,root,cache,settings,fingerprint)
    worker.process_one=process_one
