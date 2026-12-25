"""Label-blind temporal measurements. Candidates are not legal rulings."""
import math
import numpy as np

GROUPS = {
    'torso': ['left_shoulder','right_shoulder','left_hip','right_hip'],
    'arms': ['left_elbow','right_elbow','left_wrist','right_wrist'],
    'legs': ['left_knee','right_knee','left_ankle','right_ankle'],
}
JOINTS = sum(GROUPS.values(), [])
DEFAULTS = dict(lookback=7, joint_conf=.60, residual_limit=.005,
                low_motion_per_second=.08, min_low_seconds=.10,
                low_motion_per_source_frame=.003, min_low_frames=3,
                hands_gap=.12, knee_rise=.05, wrist_speed_per_second=2.5,
                ball_search_seconds=.3, contact_margin=.01, separate_margin=.04,
                anchor_count=10, max_gap_seconds=.15)
RULE_TEXT = '''연구용 보크 판정 참고 규칙(사용자가 제공한 2026 규칙 요약).
B01 / 6.02(a)(1): 주자가 있고 투수판에 중심발을 댄 투수가 투구 관련 동작을 시작한 뒤 투구를 중지한 경우.
정지 이후 움직임·다리 들기·손목 속도는 관측 단서이며, 모든 움직임이나 릴리스 미검출이 B01인 것은 아니다.
B13 / 6.02(a)(13): 주자가 있고 세트 포지션에서 완전히 정지하지 않고 타자에게 투구한 경우.
와인드업, 견제, 준비 장면이 잘린 경우를 구별해야 한다. 0.1초는 실험용 저동작 검출 기준이지 규칙의 법정 정지 시간이 아니다.
B07 / 6.02(a)(7): 주자가 있고 투수판을 밟지 않은 채 투구 관련 동작을 하는 경우.
발-투수판 접촉 관측은 추가 학습하지 않는 보조 입력이다. 미접촉만으로 보크가 되지 않는다.
2D 투영 겹침은 물리적 접촉을 보증하지 않으며, 가림이나 중심발 불명확 시 unknown을 유지한다.
공·발·릴리스가 검출되지 않았다는 것은 실제로 없었다는 뜻이 아니다.
스튜디오의 FPS는 미확인이다. 프레임 단위 관측을 초 단위로 해석하지 않는다.
MLB 영상의 초는 인코딩 시간이며 슬로모션이 섞일 수 있다. 재생 속도 미확인을 보존한다.'''


def points(row, threshold=.6):
    return {p['name']:np.asarray(p['xy_pixels'],float)
            for p in (row.get('pitcher') or {}).get('keypoints',[])
            if p.get('observed') and p.get('confidence',0)>=threshold and p.get('xy_pixels') is not None}


def connected(a,b,seconds,cfg):
    if not a.get('pitcher') or not b.get('pitcher'):return False
    if a['scene_id']!=b['scene_id'] or a['pitcher'].get('track_id')!=b['pitcher'].get('track_id'):return False
    if b.get('scene_change_suspected') or b['source_frame_index_zero_based']!=a['source_frame_index_zero_based']+1:return False
    return not seconds or 0 < b['timestamp_s']-a['timestamp_s'] <= cfg['max_gap_seconds']


def point_segment_distance(p,a,b):
    p,a,b=map(lambda x:np.asarray(x,float),(p,a,b));v=b-a
    t=float(np.clip(np.dot(p-a,v)/max(float(np.dot(v,v)),1e-12),0,1))
    return float(np.linalg.norm(p-(a+t*v)))


def segment_box_gap(a,b,box):
    """Distance from heel-to-toe segment to AABB, not just endpoint distances."""
    x0,y0,x1,y1=box;ax,ay=a;bx,by=b;t0,t1=0.,1.
    for p,q in [(-(bx-ax),ax-x0),(bx-ax,x1-ax),(-(by-ay),ay-y0),(by-ay,y1-ay)]:
        if abs(p)<1e-12:
            if q<0:break
        else:
            t=q/p
            if p<0:t0=max(t0,t)
            else:t1=min(t1,t)
            if t0>t1:break
    else:return 0.
    def point_box(v):return math.hypot(max(x0-v[0],0,v[0]-x1),max(y0-v[1],0,v[1]-y1))
    return min(point_box(a),point_box(b),*[point_segment_distance(p,a,b) for p in [(x0,y0),(x0,y1),(x1,y0),(x1,y1)]])


def foot_contact(row,cfg,pivot_side=None):
    result=dict(state='unknown',interpretation='2D_projection_only',pivot_side=pivot_side,
                left_gap_body_heights=None,right_gap_body_heights=None,physical_contact_verified=False)
    ft=row.get('foot_rubber',{});p=row.get('pitcher')
    if not p or not ft.get('quality_ok') or not ft.get('rubber_candidate'):return result
    pts=points(row,cfg['joint_conf']);height=max(p['bbox'][3]-p['bbox'][1],1)
    for side in ('left','right'):
        heel=pts.get(side+'_heel');toe=pts.get(side+'_big_toe')
        if heel is not None and toe is not None:
            result[side+'_gap_body_heights']=segment_box_gap(heel,toe,ft['rubber_candidate']['bbox'])/height
    if pivot_side in ('left','right'):
        gap=result[pivot_side+'_gap_body_heights']
        if gap is not None:
            if gap<=cfg['contact_margin']:result['state']='contact'
            elif gap>=cfg['separate_margin']:result['state']='no_contact'
    elif all(result[s+'_gap_body_heights'] is not None and result[s+'_gap_body_heights']>=cfg['separate_margin'] for s in ('left','right')):
        result['state']='no_contact'
    return result


def measure(rows, cfg=None, pivot_side=None):
    cfg={**DEFAULTS,**(cfg or {})}
    seconds=bool(rows) and all(r.get('timestamp_s') is not None for r in rows)
    unit='encoded_second' if seconds else 'source_frame'
    limit=cfg['low_motion_per_second'] if seconds else cfg['low_motion_per_source_frame']
    history=[];features=[]
    for i,r in enumerate(rows):
        p=r.get('pitcher');pts=points(r,cfg['joint_conf']);h=max(p['bbox'][3]-p['bbox'][1],1) if p else None
        f=dict(frame=r['source_frame_index_zero_based'],time_s=r.get('timestamp_s'),
               hand_gap=None,knee_height={},joint_speed={},group_speed={},low_motion_candidate=False,
               residual=None,foot_contact=foot_contact(r,cfg,pivot_side),ball_separation_candidate=[])
        if 'left_wrist' in pts and 'right_wrist' in pts:f['hand_gap']=float(np.linalg.norm(pts['left_wrist']-pts['right_wrist'])/h)
        for side in ('left','right'):
            if side+'_hip' in pts and side+'_knee' in pts:f['knee_height'][side]=float((pts[side+'_hip'][1]-pts[side+'_knee'][1])/h)
        if not p or (i and not connected(rows[i-1],r,seconds,cfg)):history=[]
        if p:history.append(r)
        history=history[-cfg['lookback']:]
        if len(history)==cfg['lookback']:
            t=np.array([x['timestamp_s'] if seconds else x['source_frame_index_zero_based'] for x in history],float)
            centered=t-t.mean();denom=float(centered@centered)
            maps=[points(x,cfg['joint_conf']) for x in history]
            scale=float(np.median([x['pitcher']['bbox'][3]-x['pitcher']['bbox'][1] for x in history]))
            residuals=[]
            if denom>0 and scale>1:
                for name in JOINTS:
                    if not all(name in m for m in maps):continue
                    xy=np.asarray([m[name] for m in maps]);slope=(centered[:,None]*xy).sum(0)/denom
                    fit=xy.mean(0)+centered[:,None]*slope
                    f['joint_speed'][name]=float(np.linalg.norm(slope)/scale)
                    residuals.append(float(np.sqrt(np.mean(np.sum((xy-fit)**2,axis=1)))/scale))
                if residuals:f['residual']=float(np.quantile(residuals,.9))
                for group,names in GROUPS.items():
                    f['group_speed'][group]=float(np.quantile([f['joint_speed'][n] for n in names],.9)) if all(n in f['joint_speed'] for n in names) else None
                f['low_motion_candidate']=bool(f['residual'] is not None and f['residual']<=cfg['residual_limit'] and
                    all(f['group_speed'].get(g) is not None and f['group_speed'][g]<=limit for g in GROUPS))
        features.append(f)
    # Ball association is a candidate, never a confirmed release or ball possession.
    if seconds:
        for i,f in enumerate(features):
            r=rows[i];pts=points(r,cfg['joint_conf']);p=r.get('pitcher')
            if not p:continue
            h=max(p['bbox'][3]-p['bbox'][1],1)
            centers=[np.array([(d['bbox'][0]+d['bbox'][2])/2,(d['bbox'][1]+d['bbox'][3])/2]) for d in r.get('ball_detections',[])]
            for side in ('left','right'):
                wrist=pts.get(side+'_wrist')
                if wrist is None or f['joint_speed'].get(side+'_wrist',0)<cfg['wrist_speed_per_second']:continue
                if not any(np.linalg.norm(c-wrist)/h<=.12 for c in centers):continue
                for j in range(i+1,len(rows)):
                    nxt=rows[j]
                    if not connected(rows[j-1],nxt,seconds,cfg) or nxt['timestamp_s']-r['timestamp_s']>cfg['ball_search_seconds']:break
                    wp=points(nxt,cfg['joint_conf']).get(side+'_wrist')
                    if wp is None:continue
                    if any(.15<np.linalg.norm(np.array([(d['bbox'][0]+d['bbox'][2])/2,(d['bbox'][1]+d['bbox'][3])/2])-wp)/h<.8 for d in nxt.get('ball_detections',[])):
                        f['ball_separation_candidate'].append(dict(side=side,later_frame=nxt['source_frame_index_zero_based']))
                        break
    runs=[];cur=[]
    def finish():
        if not cur:return
        duration=rows[cur[-1]]['timestamp_s']-rows[cur[0]]['timestamp_s'] if seconds else None
        if (seconds and duration>=cfg['min_low_seconds']) or (not seconds and len(cur)>=cfg['min_low_frames']):
            runs.append(dict(start=cur[0],end=cur[-1],start_frame=features[cur[0]]['frame'],end_frame=features[cur[-1]]['frame'],
                             duration_encoded_s=duration,frames=len(cur)))
    for i,f in enumerate(features):
        if cur and not connected(rows[cur[-1]],rows[i],seconds,cfg):finish();cur=[]
        if f['low_motion_candidate']:cur.append(i)
        else:finish();cur=[]
    finish()
    # Compare knee height only with a preceding low-motion endpoint in the same track.
    # This is a visual candidate, not a verified pitching-phase or free-foot label.
    endpoints={r['end'] for r in runs};reference=None
    for i,f in enumerate(features):
        if i and not connected(rows[i-1],rows[i],seconds,cfg):reference=None
        f['knee_rise_from_previous_low']={}
        if reference is not None:
            for side,height in f['knee_height'].items():
                if side in reference:
                    f['knee_rise_from_previous_low'][side]=height-reference[side]
        if i in endpoints:reference=dict(f['knee_height'])
    return dict(time_unit=unit,features=features,low_motion_runs=runs,config=cfg,
                original_motion_speed_verified=False,release_is_candidate_only=True)


def select_anchors(rows, measured, count=10):
    cfg=measured['config'];seconds=measured['time_unit']=='encoded_second'
    valid=[i for i,r in enumerate(rows) if r.get('pitcher')]
    if len(valid)<12:raise ValueError('Too few pitcher observations; inspect ROI/detections before training')
    blocks=[];block=[]
    for i in valid:
        if block and (i!=block[-1]+1 or not connected(rows[block[-1]],rows[i],seconds,cfg)):
            blocks.append(block);block=[]
        block.append(i)
    if block:blocks.append(block)
    chosen={}
    def add(i,why):
        if i in valid and len(chosen)<count:chosen.setdefault(i,why)
    # Allocate at least start/middle/end to multiple observation blocks rather than labelling each block BALK.
    major=sorted(sorted(blocks,key=len,reverse=True)[:min(3,max(1,count//3))],key=lambda b:b[0])
    for b in major:
        add(b[0],'observed block start');add(b[-1],'observed block end')
    for run in measured['low_motion_runs']:
        add(run['start'],'low-motion candidate start');add(run['end'],'low-motion candidate end')
        if run['end']+1 in valid:add(run['end']+1,'post-candidate context')
        if len(chosen)>=count-2:break
    for i,f in enumerate(measured['features']):
        if f['ball_separation_candidate']:add(i,'wrist/ball separation candidate')
    while len(chosen)<min(count,len(valid)):
        add(max((i for i in valid if i not in chosen),key=lambda i:min(abs(i-j) for j in chosen)),'timeline coverage')
    return sorted(chosen.items())


def compact_measurements(rows, measured, anchors):
    features=measured['features'];cfg=measured['config'];summaries=[]
    for i,why in anchors:
        f=features[i];r=rows[i];contact=dict(f['foot_contact'])
        # Require three contiguous same-state observations before passing a contact estimate.
        if i<2 or any(not connected(rows[j-1],rows[j],measured['time_unit']=='encoded_second',cfg) for j in (i-1,i)) or any(features[j]['foot_contact']['state']!=contact['state'] for j in range(max(0,i-2),i+1)):
            contact['state']='unknown'
        summaries.append(dict(frame=f['frame'],time_s=f['time_s'],selection_reason=why,
            hand_gap=f['hand_gap'],hands_close_candidate=f['hand_gap'] is not None and f['hand_gap']<=cfg['hands_gap'],
            group_speed=f['group_speed'],low_motion_candidate=f['low_motion_candidate'],knee_height=f['knee_height'],
            knee_rise_from_previous_low=f['knee_rise_from_previous_low'],
            wrist_speed={s:f['joint_speed'].get(s+'_wrist') for s in ['left','right']},
            ball_separation_candidate=f['ball_separation_candidate'],ball_detection_count=len(r.get('ball_detections',[])),
            foot_rubber_contact=contact))
    return dict(time_unit=measured['time_unit'],source_frames=len(rows),pitcher_observed_frames=sum(bool(r.get('pitcher')) for r in rows),
        low_motion_runs=[{k:v for k,v in run.items() if k not in {'start','end'}} for run in measured['low_motion_runs'][:12]],
        low_motion_run_count=len(measured['low_motion_runs']),anchors=summaries,
        thresholds=cfg,runner_presence='unknown',posture='not_determined',
        original_motion_speed_verified=False,
        limitations=['observations are not rule verdicts','no detection does not prove absence','encoded time may contain replay slow motion',
                     'source-frame time is not seconds','2D projected foot/rubber relation is not verified physical contact'])
