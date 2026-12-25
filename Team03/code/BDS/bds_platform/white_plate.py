"""Self-recorded clips: use a stable white footboard as the assumed rubber.

CPU OpenCV geometry, not an additional trained detector. The caller installs
this extension only in self_cv_worker. No learned detections are fabricated.
"""
import hashlib
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np

VERSION = 'self_white_platform_v2_multilevel'
SOURCE = 'white_platform_assumed'
DEFAULTS = dict(enabled=True, white_value_min=165, white_value_steps=(185,200,215,230,240), white_saturation_max=75,
    min_long_body=.12, max_long_body=.80, min_short_body=.008, max_short_body=.16,
    min_aspect=1.8, max_aspect=16., min_rectangularity=.55, max_shoe_overlap=.65,
    max_tilt_degrees=45., foot_search_side=.45, foot_search_above=.16,
    foot_search_below=.18, max_foot_gap=.24, confirm_frames=5,
    stable_center_body=.035, stable_size_ratio=1.65, ambiguity_margin=.06,
    max_frame_time_gap=.2)


def _valid_box(b):
    return b is not None and len(b)==4 and all(isinstance(x,(int,float)) and math.isfinite(x) for x in b) and b[2]>b[0] and b[3]>b[1]


def _point_gap(p,b):
    return math.hypot(max(b[0]-p[0],0,p[0]-b[2]),max(b[1]-p[1],0,p[1]-b[3]))


def _center(b):return [(b[0]+b[2])/2,(b[1]+b[3])/2]


def _iou(a,b):
    area=max(0,min(a[2],b[2])-max(a[0],b[0]))*max(0,min(a[3],b[3])-max(a[1],b[1]))
    return area/max(1.,(a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-area)


def feet(row):
    points={}
    for k in (row.get('pitcher') or {}).get('keypoints',[]):
        xy=k.get('xy_pixels')
        if (k.get('observed') and (k.get('confidence') or 0)>=.35 and xy is not None and len(xy)==2
                and all(math.isfinite(float(x)) for x in xy)):
            points[k['name']]=xy
    return points


def find_candidates(frame,row,config=None):
    cfg={**DEFAULTS,**(config or {})};p=row.get('pitcher');H,W=frame.shape[:2]
    pb=(p or {}).get('bbox')
    if not _valid_box(pb):return [],None
    body=pb[3]-pb[1];points=feet(row)
    soles=[xy for n,xy in points.items() if n in {'left_heel','right_heel','left_big_toe','right_big_toe','left_ankle','right_ankle'}]
    if not soles:soles=[[(pb[0]+pb[2])/2,pb[3]]]
    # Limit vertical range to the lower foot. A lifted knee/foot must not bring
    # the white-shirt search area into the ground search.
    ground=max(v[1] for v in soles)
    grounded=[v for v in soles if v[1]>=ground-.20*body]
    x0=max(0,int(min(v[0] for v in grounded)-cfg['foot_search_side']*body))
    x1=min(W,int(max(v[0] for v in grounded)+cfg['foot_search_side']*body))
    y0=max(0,int(ground-cfg['foot_search_above']*body));y1=min(H,int(ground+cfg['foot_search_below']*body))
    roi=[x0,y0,x1,y1]
    if x1-x0<16 or y1-y0<8:return [],roi
    hsv=cv2.cvtColor(frame[y0:y1,x0:x1],cv2.COLOR_BGR2HSV)
    shoe=np.zeros(hsv.shape[:2],np.uint8)
    for side in ('left','right'):
        heel=points.get(side+'_heel');toe=points.get(side+'_big_toe')
        if heel is None or toe is None:continue
        a=(int(min(heel[0],toe[0])-.025*body)-x0,int(min(heel[1],toe[1])-.055*body)-y0)
        b=(int(max(heel[0],toe[0])+.025*body)-x0,int(max(heel[1],toe[1])+.008*body)-y0)
        cv2.rectangle(shoe,a,b,255,-1)
    # On bright concrete the low threshold can merge ground and paper into
    # one oversized contour. Search several levels, then merge duplicates of
    # the same board; genuinely distinct boards remain ambiguous.
    thresholds=sorted({int(cfg['white_value_min']), *[int(v) for v in cfg['white_value_steps'] if v>=cfg['white_value_min']]})
    candidates=[]
    for threshold in thresholds:
        candidates.extend(_components(hsv,shoe,body,grounded,x0,y0,cfg,threshold))
    unique=[]
    for c in sorted(candidates,key=lambda c:c['geometry_score'],reverse=True):
        if any(_iou(c['bbox'],other['bbox'])>=.45 for other in unique):continue
        unique.append(c)
    return unique,roi


def _components(hsv,shoe,body,grounded,x0,y0,cfg,threshold):
    white=cv2.inRange(hsv,np.array([0,0,threshold],np.uint8),np.array([179,cfg['white_saturation_max'],255],np.uint8))
    kernel=max(1,int(round(body*.003)))
    closed=cv2.morphologyEx(white,cv2.MORPH_CLOSE,np.ones((kernel,kernel),np.uint8))
    contours,_=cv2.findContours(closed,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    candidates=[]
    for contour in contours:
        area=float(cv2.contourArea(contour))
        if area<8:continue
        rect=cv2.minAreaRect(contour);a,b=map(float,rect[1]);long,short=max(a,b),min(a,b)
        if short<2 or not cfg['min_long_body']<=long/body<=cfg['max_long_body'] or not cfg['min_short_body']<=short/body<=cfg['max_short_body']:continue
        if not cfg['min_aspect']<=long/short<=cfg['max_aspect']:continue
        rectangularity=area/max(a*b,1.)
        if rectangularity<cfg['min_rectangularity']:continue
        quad=cv2.boxPoints(rect);edges=np.roll(quad,-1,axis=0)-quad
        v=edges[int(np.argmax(np.linalg.norm(edges,axis=1)))]
        angle=abs(math.degrees(math.atan2(float(v[1]),float(v[0]))))%180
        angle=min(angle,180-angle)
        if angle>cfg['max_tilt_degrees']:continue
        bx,by,bw,bh=cv2.boundingRect(contour);box=[float(x0+bx),float(y0+by),float(x0+bx+bw),float(y0+by+bh)]
        distance=min(_point_gap(point,box) for point in grounded)/body
        if distance>cfg['max_foot_gap']:continue
        component=np.zeros_like(white);cv2.drawContours(component,[contour],-1,255,-1)
        visible=(component>0)&(white>0);white_pixels=int(visible.sum())
        shoe_overlap=float(((shoe>0)&visible).sum())/max(white_pixels,1)
        if shoe_overlap>cfg['max_shoe_overlap']:continue
        occupancy=white_pixels/max(1,int((component>0).sum()))
        score=.5*min(rectangularity,1.)+.3*occupancy+.2*max(0,1-distance/cfg['max_foot_gap'])
        candidates.append(dict(bbox=box,polygon_xy=(quad+[x0,y0]).tolist(),
            geometry_score=round(float(score),5),rectangularity=round(rectangularity,5),
            shoe_overlap=round(shoe_overlap,5),foot_gap_body=round(distance,5),tilt_degrees=round(angle,3),
            white_value_threshold=int(threshold)))
    return candidates


class WhitePlate:
    def __init__(self,config=None):
        self.config={**DEFAULTS,**(config or {})}
        if not (0<=self.config['white_value_min']<=255 and 0<=self.config['white_saturation_max']<=255 and self.config['confirm_frames']>=2):
            raise ValueError('Invalid white-platform thresholds')
        self.reset()

    def reset(self):
        self.previous=None;self.anchor=None;self.count=0;self.key=None;self.last_frame=None;self.last_time=None

    def process(self,frame,row,rubber_class,foot_function,cv_config):
        if not self.config['enabled']:return row
        start=time.perf_counter();p=row.get('pitcher');frame_id=row['source_frame_index_zero_based'];ts=row.get('timestamp_s')
        key=(row.get('scene_id'),(p or {}).get('track_id'),frame.shape[:2])
        bad_time=self.last_time is not None and ts is not None and not 0<ts-self.last_time<=self.config['max_frame_time_gap']
        if key!=self.key or self.last_frame is None or frame_id!=self.last_frame+1 or row.get('scene_change_suspected') or bad_time or not p or p.get('track_id') is None:
            self.reset()
        self.key,self.last_frame,self.last_time=key,frame_id,ts
        record=dict(version=VERSION,source_mode='self',identity_assumption='user_treats_white_footboard_as_pitching_rubber',
            status='not_observed',candidate=None,stable_frames=0,plate_identity_verified=False,
            held_coordinates_used=False,config=self.config)
        row['white_plate_observation']=record
        existing=row.get('foot_rubber') or {}
        if existing.get('quality_ok') and existing.get('rubber_candidate'):
            record['status']='baseballcv_candidate_used';self.previous=self.anchor=None;self.count=0
            return row
        candidates,roi=find_candidates(frame,row,self.config);record['search_roi']=roi
        record['candidate_count']=len(candidates)
        choice=None
        if candidates:
            if self.previous:
                linked=[c for c in candidates if _iou(c['bbox'],self.previous['bbox'])>=.25]
                if len(linked)==1:choice=linked[0]
            if choice is None and (len(candidates)==1 or candidates[0]['geometry_score']-candidates[1]['geometry_score']>=self.config['ambiguity_margin']):
                choice=candidates[0]
        if choice is None:
            self.previous=self.anchor=None;self.count=0
            record['status']='ambiguous' if candidates else 'not_observed'
        else:
            body=max(1,p['bbox'][3]-p['bbox'][1]);box=choice['bbox']
            # Compare with a fixed anchor, not only the previous frame: a slowly
            # moving shoe must not accumulate arbitrary motion into a stable plate.
            stable=False
            if self.previous is not None and self.anchor is not None:
                a=self.anchor['bbox'];c,d=_center(a),_center(box)
                size=max((box[2]-box[0])/(a[2]-a[0]),(a[2]-a[0])/(box[2]-box[0]),
                         (box[3]-box[1])/(a[3]-a[1]),(a[3]-a[1])/(box[3]-box[1]))
                stable=math.dist(c,d)/body<=self.config['stable_center_body'] and size<=self.config['stable_size_ratio'] and _iou(a,box)>=.25
            if stable:self.count+=1
            else:self.anchor=choice;self.count=1
            self.previous=choice;record.update(candidate=choice,stable_frames=self.count,status='pending')
            if self.count>=self.config['confirm_frames']:
                candidate={**choice,'class_id':int(rubber_class),'track_id':None,
                    'confidence':choice['geometry_score'],'confidence_kind':'heuristic_geometry_not_model_probability',
                    'detection_source':SOURCE,'plate_identity_verified':False,
                    'stable_frames':self.count,'observed_this_frame':True}
                # Existing downstream code uses the numeric confidence field as
                # an eligibility score. Its non-model meaning is exported below.
                row['rubber_detections_model']=row.get('rubber_detections') or []
                row['rubber_detections']=[*row['rubber_detections_model'],candidate]
                row['foot_rubber']=foot_function(p,[candidate],cv_config)
                row['foot_rubber'].update(plate_source=SOURCE,plate_identity_verified=False,
                    identity_assumption=record['identity_assumption'])
                record['status']='used' if row['foot_rubber']['quality_ok'] else 'geometry_quality_insufficient'
        elapsed=1000*(time.perf_counter()-start)
        timing=row.setdefault('timing_ms',{});timing['white_plate']=elapsed;timing['cv_total']=timing.get('cv_total',0)+elapsed
        return row


def install(engine_module,config=None):
    cls=engine_module.PitcherCVEngine
    if getattr(cls,'_white_plate_installed',False):return
    original=cls.step
    def step(self,frame,*args,**kwargs):
        row=original(self,frame,*args,**kwargs)
        if not hasattr(self,'_white_plate'):self._white_plate=WhitePlate(config)
        return self._white_plate.process(frame,row,self.rubber_class,engine_module.foot_rubber_evidence,self.config)
    cls.step=step;cls._white_plate_installed=True


def install_worker_cache(worker,config=None):
    original=worker.process_one
    data=Path(__file__).read_bytes()+json.dumps({**DEFAULTS,**(config or {})},sort_keys=True).encode()
    def process_one(engine,row,root,cache,settings,fingerprint):
        fingerprint=hashlib.sha256(fingerprint.encode()+data).hexdigest()
        return original(engine,row,root,cache,settings,fingerprint)
    worker.process_one=process_one
