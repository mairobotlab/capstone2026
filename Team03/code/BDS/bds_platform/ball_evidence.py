"""Conservative same-scene ball proximity/trajectory candidates, not possession or throw verdicts."""
import math

VERSION='ball_proximity_track_v1'
CONFIG=dict(confidence=.25,near=.08,away=.15,near_frames=2,away_frames=2,
            max_step=.50,prediction_tolerance=.30,max_near_to_far_seconds=.5,min_relative_displacement=.10)
GUIDANCE=('ball_sequence의 near_hand는 손 근처 공 후보이지 공 보유 확정이 아니다. '
          '분리 후보는 같은 공으로 추정한 연속 검출이 손 근처에서 떨어져 이동한 관측이다. '
          '송구·투구·낙구의 구분은 미확인이다. status=UNKNOWN은 던짐/안 던짐 어느 쪽의 증거도 아니다. '
          '나중에 공을 던진 모습 또는 분리 후보가 있어도 그 전에 투구 관련 동작을 중단했는지는 별도로 판단해야 한다. '
          '반대로 손목 동작이나 투구 모양만 보고 실제 공을 던졌다고 확정하지 않는다.')


def _center(b):return [(b[0]+b[2])/2,(b[1]+b[3])/2]
def _dist(a,b):return math.hypot(a[0]-b[0],a[1]-b[1])


def enrich(rows,measured):
    from measurements import connected,points
    cfg=CONFIG;features=measured['features'];seconds=measured['time_unit']=='encoded_second'
    if len(rows)!=len(features) or any(r['source_frame_index_zero_based']!=f['frame'] for r,f in zip(rows,features)):
        raise ValueError('Ball observations are not frame-aligned')
    states={s:None for s in ('left','right')};events=[];near_count=0
    for i,(row,f) in enumerate(zip(rows,features)):
        f['legacy_ball_separation_candidate']=f['ball_separation_candidate']
        f['ball_separation_candidate']=[]
        f['ball_near_hand_candidate']=[]
        p=row.get('pitcher');pts=points(row,measured['config']['joint_conf'])
        if i==0 or not connected(rows[i-1],row,seconds,measured['config']):states={s:None for s in states}
        if not p:continue
        h=max(1,p['bbox'][3]-p['bbox'][1]);body=_center(p['bbox'])
        balls=[]
        for d in row.get('ball_detections') or []:
            b=d['bbox'];w=b[2]-b[0];hh=b[3]-b[1]
            if d.get('confidence',0)>=cfg['confidence'] and min(w,hh)>0 and max(w,hh)/h<=.08 and max(w,hh)/min(w,hh)<=3:
                balls.append(dict(center=_center(b),confidence=d['confidence'],source=d.get('detection_source','full_frame')))
        for side in states:
            wrist=pts.get(side+'_wrist')
            if wrist is None or not all(math.isfinite(float(x)) for x in wrist):states[side]=None;continue
            near=[b for b in balls if _dist(b['center'],wrist)/h<=cfg['near']]
            if near:f['ball_near_hand_candidate'].append(side)
            s=states[side]
            if s is not None:
                pred=s['last'] if s['previous'] is None else [2*s['last'][k]-s['previous'][k] for k in (0,1)]
                matches=sorted([b for b in balls if _dist(b['center'],s['last'])/h<=cfg['max_step']],key=lambda b:_dist(b['center'],pred))
                chosen=matches[0] if matches and _dist(matches[0]['center'],pred)/h<=cfg['prediction_tolerance'] else None
                if len(matches)>1 and abs(_dist(matches[1]['center'],pred)-_dist(matches[0]['center'],pred))/h<.02:chosen=None
                if chosen is None:s=None
            else:chosen=None
            if s is None:
                # Ambiguous simultaneous balls near one wrist cannot seed a track.
                if len(near)==1:
                    b=near[0];s=dict(previous=None,last=b['center'],near=1,away=0,last_near=i,
                        origin=[b['center'][k]-body[k] for k in (0,1)],emitted=False)
                states[side]=s;continue
            center=chosen['center'];gap=_dist(center,wrist)/h
            s['previous'],s['last']=s['last'],center
            if gap<=cfg['near']:
                s['near']=s['near']+1 if s['last_near']==i-1 else 1
                s['away']=0;s['last_near']=i;s['origin']=[center[k]-body[k] for k in (0,1)]
                s['emitted']=False
            else:
                elapsed=row.get('timestamp_s')-rows[s['last_near']].get('timestamp_s') if seconds else None
                if elapsed is None or elapsed>cfg['max_near_to_far_seconds']:
                    states[side]=None;continue
                displacement=_dist([center[k]-body[k] for k in (0,1)],s['origin'])/h
                s['away']=s['away']+1 if gap>=cfg['away'] and displacement>=cfg['min_relative_displacement'] else 0
                if s['near']>=cfg['near_frames'] and s['away']>=cfg['away_frames'] and not s['emitted']:
                    start=s['last_near'];end=f['frame']
                    event=dict(side=side,later_frame=end,method=VERSION,trajectory_identity_verified=False)
                    features[start]['ball_separation_candidate'].append(event)
                    events.append(dict(frame=features[start]['frame'],later_frame=end,wrist_side=side,method=VERSION))
                    s['emitted']=True
            states[side]=s
        near_count+=bool(f['ball_near_hand_candidate'])
    measured['ball_sequence']=dict(version=VERSION,thresholds=cfg,near_hand_frames=near_count,
        roi_processed_frames=sum('ball_refinement' in r for r in rows),
        roi_ball_frames=sum(any(b.get('detection_source')=='hand_roi' for b in r.get('ball_detections',[])) for r in rows),
        separation_candidates=events[:8],candidate_count=len(events),candidates_omitted=max(0,len(events)-8),
        status='SEPARATION_CANDIDATE' if events else 'UNKNOWN',
        possession_verified=False,pitch_or_pickoff_or_drop='UNKNOWN',
        missing_detection_means_not_thrown=False,later_release_rules_out_prior_interruption=False,
        interpretation='2D ball-hand proximity/trajectory candidates, not possession or pitch/pickoff/drop verification.')
    return measured
