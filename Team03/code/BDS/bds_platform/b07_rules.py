"""Independent B07 visual rule: no hand-join, phase, ball, Qwen dependency.

Pitch-motion recognition is a conservative, unvalidated 2D heuristic. The
rule tests plate separation at motion onset, not any off-plate frame later.
"""
import math
from statistics import median

VERSION = 'b07_initiation_v2'
DEFAULTS = dict(joint_conf=.60, max_gap_seconds=.15, baseline_frames=3,
    baseline_range=.015, onset_rise=.015, knee_rise=.045, ankle_rise=.035,
    support_drift=.035, motion_confirm_frames=2, wrist_excursion=.10,
    leg_only_knee_rise=.07, leg_only_ankle_rise=.055,
    elbow_excursion=.05, arm_extension_change=.06, motion_window_seconds=1.5,
    motion_window_frames=45, reset_seconds=.30, reset_frames=9,
    contact_margin=.01, separate_margin=.04, off_min_frames=3)
SIDES = ('left','right')
LOWER = [s+'_'+j for s in SIDES for j in ('hip','knee','ankle')]


def number(x):return isinstance(x,(int,float)) and not isinstance(x,bool) and math.isfinite(x)


def connected(a,b,cfg):
    pa,pb=a.get('pitcher') or {},b.get('pitcher') or {}
    if not pa or not pb or pa.get('track_id') is None or pa.get('track_id')!=pb.get('track_id'):return False
    if a.get('scene_id')!=b.get('scene_id') or a.get('camera_id')!=b.get('camera_id') or b.get('scene_change_suspected'):return False
    if b['source_frame_index_zero_based']!=a['source_frame_index_zero_based']+1:return False
    ta,tb=a.get('timestamp_s'),b.get('timestamp_s')
    if ta is None and tb is None:return True
    return number(ta) and number(tb) and 0<tb-ta<=cfg['max_gap_seconds']


def snapshot(row,cfg):
    p=row.get('pitcher') or {};box=p.get('bbox')
    if not box or len(box)!=4 or not all(number(v) for v in box) or box[3]-box[1]<=1 or p.get('track_id') is None:return None
    pts={}
    for q in p.get('keypoints',[]):
        xy=q.get('xy_pixels');conf=q.get('confidence')
        if q.get('observed') and number(conf) and conf>=cfg['joint_conf'] and xy is not None and len(xy)==2 and all(number(x) for x in xy):pts[q['name']]=xy
    if not all(n in pts for n in LOWER):return None
    h=box[3]-box[1];hip=[(pts['left_hip'][d]+pts['right_hip'][d])/2 for d in (0,1)]
    return {k:[(v[d]-hip[d])/h for d in (0,1)] for k,v in pts.items()}


def grounded(p):
    return p is not None and all(p[s+'_knee'][1]-p[s+'_hip'][1]>=.07 and p[s+'_ankle'][1]-p[s+'_hip'][1]>=.18 for s in SIDES)


def stable(poses,cfg,arms=False):
    if len(poses)<cfg['baseline_frames'] or not all(grounded(p) for p in poses):return False
    names=LOWER+([s+'_'+j for s in SIDES for j in ('elbow','wrist')] if arms else [])
    if not all(all(n in p for n in names) for p in poses):return False
    return all(math.hypot(max(p[n][0] for p in poses)-min(p[n][0] for p in poses),
                          max(p[n][1] for p in poses)-min(p[n][1] for p in poses))<=cfg['baseline_range'] for n in names)


def reference(poses):
    keys=set(poses[0]).intersection(*(set(p) for p in poses[1:]))
    return {n:[median(p[n][d] for p in poses) for d in (0,1)] for n in keys}


def stamp(row):return dict(frame=row['source_frame_index_zero_based'],time_s=row.get('timestamp_s'))


def arm_evidence(base,p,cfg):
    if p is None:return None
    for s in SIDES:
        w,e,sh=[s+'_'+j for j in ('wrist','elbow','shoulder')]
        if not all(n in base and n in p for n in (w,e,sh)):continue
        dw=math.dist(base[w],p[w]);de=math.dist(base[e],p[e])
        extension=abs(math.dist(p[w],p[sh])-math.dist(base[w],base[sh]))
        if dw>=cfg['wrist_excursion'] and de>=cfg['elbow_excursion'] and extension>=cfg['arm_extension_change']:
            return dict(side=s,wrist_excursion=dw,elbow_excursion=de,arm_extension_change=extension)
    return None


def motions(rows,cfg):
    """Observe pitching initiation, not delivery completion; rearm only at rest.

    No SET/WINDUP classification or stop duration is required. Truncated clips,
    arm-only motions and missing lower joints remain unconfirmed. A stronger
    supported leg lift does not require any arm swing or later delivery.
    """
    poses=[snapshot(r,cfg) for r in rows];blocks=[];block=[]
    for i,r in enumerate(rows):
        if block and not connected(rows[block[-1]],r,cfg):blocks.append(block);block=[]
        if poses[i] is None:
            if block:blocks.append(block);block=[]
        else:block.append(i)
    if block:blocks.append(block)
    events=[];unconfirmed=0
    for block in blocks:
        cursor=0
        while cursor+cfg['baseline_frames']<len(block):
            base=None
            for k in range(cursor+cfg['baseline_frames']-1,len(block)):
                ix=block[k-cfg['baseline_frames']+1:k+1]
                if stable([poses[i] for i in ix],cfg):base=reference([poses[i] for i in ix]);break
            if base is None:break
            onset=None
            for j in range(k+1,len(block)):
                p=poses[block[j]]
                if any(base[s+'_knee'][1]-p[s+'_knee'][1]>=cfg['onset_rise'] and base[s+'_ankle'][1]-p[s+'_ankle'][1]>=cfg['onset_rise'] for s in SIDES):
                    onset=j;break
            if onset is None:break
            idx=block[onset];t0=rows[idx].get('timestamp_s');window=[]
            for j in range(onset,len(block)):
                ti=rows[block[j]].get('timestamp_s')
                if number(t0) and number(ti):
                    if ti-t0>cfg['motion_window_seconds']:break
                elif j-onset>=cfg['motion_window_frames']:break
                window.append(j)
            lift_counts={s:0 for s in SIDES};strong_counts={s:0 for s in SIDES}
            lift=None;strong_lift=None;arm=None;arm_count=0;last_arm_side=None;finish=None
            for j in window:
                p=poses[block[j]]
                for s in SIDES:
                    other='right' if s=='left' else 'left'
                    kr=base[s+'_knee'][1]-p[s+'_knee'][1];ar=base[s+'_ankle'][1]-p[s+'_ankle'][1]
                    support=math.dist(base[other+'_ankle'],p[other+'_ankle'])
                    ok=kr>=cfg['knee_rise'] and ar>=cfg['ankle_rise'] and support<=cfg['support_drift']
                    lift_counts[s]=lift_counts[s]+1 if ok else 0
                    strong_ok=ok and kr>=cfg['leg_only_knee_rise'] and ar>=cfg['leg_only_ankle_rise']
                    strong_counts[s]=strong_counts[s]+1 if strong_ok else 0
                    if lift is None and lift_counts[s]>=cfg['motion_confirm_frames']:
                        lift=dict(side=s,frame=rows[block[j]]['source_frame_index_zero_based'],knee_rise=kr,ankle_rise=ar,support_drift=support)
                    if strong_lift is None and strong_counts[s]>=cfg['motion_confirm_frames']:
                        strong_lift=dict(side=s,frame=rows[block[j]]['source_frame_index_zero_based'],knee_rise=kr,ankle_rise=ar,support_drift=support)
                ae=arm_evidence(base,p,cfg)
                arm_count=arm_count+1 if ae and ae['side']==last_arm_side else 1 if ae else 0
                last_arm_side=ae['side'] if ae else None
                if arm is None and arm_count>=cfg['motion_confirm_frames']:
                    arm={**ae,**stamp(rows[block[j]])}
                if strong_lift or (lift and arm):finish=j;break
            if finish is not None:
                events.append(dict(onset_index=idx,baseline_end=stamp(rows[block[k]]),onset=stamp(rows[idx]),
                    confirmed=stamp(rows[block[finish]]),leg=strong_lift or lift,arm=arm,
                    method='supported_leg_lift_initiation' if strong_lift else 'leg_lift_and_arm_initiation',
                    arm_action_required=False,delivery_required=False,pitch_motion_verified=False))
            else:unconfirmed+=1
            # Do not reinterpret a lifted support foot/follow-through as a new pitch.
            cursor=len(block)
            reset_start=(finish if finish is not None else window[-1])+1
            for j in range(reset_start,len(block)):
                if number(rows[block[j]].get('timestamp_s')):
                    a=j
                    while a>reset_start and rows[block[j]]['timestamp_s']-rows[block[a]]['timestamp_s']<cfg['reset_seconds']:a-=1
                    if rows[block[j]]['timestamp_s']-rows[block[a]]['timestamp_s']<cfg['reset_seconds']:continue
                else:a=j-cfg['reset_frames']+1
                if a>=reset_start and stable([poses[i] for i in block[a:j+1]],cfg,arms=True):cursor=a;break
    return events,unconfirmed


def feet_at(row,feature,cfg):
    ft=row.get('foot_rubber') or {};plate=ft.get('rubber_candidate') or {};fc=feature.get('foot_contact') or {}
    box=plate.get('bbox');conf=plate.get('confidence')
    valid=bool(ft.get('quality_ok') and box and len(box)==4 and all(number(x) for x in box) and box[2]>box[0] and box[3]>box[1] and number(conf) and conf>=.4)
    gaps=[fc.get(s+'_gap_body_heights') for s in SIDES]
    valid=valid and all(number(g) and g>=0 for g in gaps)
    joints={q['name']:q for q in (row.get('pitcher') or {}).get('keypoints',[])}
    for name in [s+'_'+j for s in SIDES for j in ('heel','big_toe')]:
        q=joints.get(name,{})
        xy=q.get('xy_pixels');confidence=q.get('confidence')
        valid=valid and q.get('observed',False) and number(confidence) and confidence>=cfg['joint_conf'] and xy is not None and len(xy)==2 and all(number(v) for v in xy)
    return {**stamp(row),'valid':bool(valid),'left_gap':gaps[0] if valid else None,
        'right_gap':gaps[1] if valid else None,'plate_source':plate.get('detection_source','baseballcv' if plate else 'unknown'),
        'plate_bbox':box if valid else None}


def evaluate(rows,features,config=None):
    cfg={**DEFAULTS,**(config or {})}
    if len(rows)!=len(features) or any(r['source_frame_index_zero_based']!=f['frame'] for r,f in zip(rows,features)):
        raise ValueError('B07 observation/measurement frame mismatch')
    if not (0<=cfg['contact_margin']<cfg['separate_margin'] and cfg['off_min_frames']>=3 and cfg['baseline_frames']>=3 and cfg['motion_confirm_frames']>=2):
        raise ValueError('Invalid B07 rule thresholds')
    events,unconfirmed=motions(rows,cfg);evaluations=[]
    for event in events:
        i=event['onset_index'];start=i-cfg['off_min_frames']+1
        indices=list(range(start,i+1)) if start>=0 else []
        contiguous=len(indices)==cfg['off_min_frames'] and all(connected(rows[a],rows[b],cfg) for a,b in zip(indices,indices[1:]))
        samples=[feet_at(rows[j],features[j],cfg) for j in indices]
        quality=contiguous and all(s['valid'] for s in samples)
        # Require plate boxes to stay in place across the contact evidence window.
        if quality:
            boxes=[s['plate_bbox'] for s in samples];h=rows[i]['pitcher']['bbox'][3]-rows[i]['pitcher']['bbox'][1]
            centers=[[(b[0]+b[2])/2,(b[1]+b[3])/2] for b in boxes]
            quality=all(math.dist(centers[0],c)/h<=.035 for c in centers)
            size=lambda b:(b[2]-b[0],b[3]-b[1])
            base_size=size(boxes[0])
            quality=quality and all(max(v/ref,ref/v)<=1.65 for b in boxes for v,ref in zip(size(b),base_size))
        state='UNKNOWN';reason='foot_or_plate_observation_incomplete'
        if quality:
            if all(min(s['left_gap'],s['right_gap'])>=cfg['separate_margin'] for s in samples):
                state='MATCH';reason='both_feet_separated_before_and_at_pitch_motion_onset'
            elif any(min(s['left_gap'],s['right_gap'])<=cfg['contact_margin'] for s in samples):
                state='NO_MATCH';reason='plate_contact_near_motion_onset'
            else:reason='distance_in_uncertain_margin'
        evaluations.append({**event,'state':state,'reason':reason,'foot_samples':samples})
    matches=[e for e in evaluations if e['state']=='MATCH']
    state='MATCH' if matches else 'UNKNOWN' if not evaluations or any(e['state']=='UNKNOWN' for e in evaluations) else 'NO_MATCH'
    return dict(version=VERSION,clause='6.02(a)(7)',state=state,rule_satisfied=bool(matches),
        requires_runner=True,frames_scanned=len(rows),motion_event_count=len(events),unconfirmed_motion_count=unconfirmed,
        events=evaluations,match_count=len(matches),config=cfg,hand_join_required=False,qwen_used=False,
        pivot_side='unknown',separation_policy='both_feet_required_when_pivot_unknown',
        physical_contact_verified=False,motion_classifier_validated=False)


def combine(probability,thresholds,runners,b07,b01=None):
    if not number(probability) or not 0<=probability<=1:raise ValueError('Invalid model probability')
    raw='balk' if probability>=thresholds['balk'] else 'suspect' if probability>=thresholds['suspect'] else 'normal'
    matched=b07.get('state')=='MATCH' and b07.get('rule_satisfied') is True
    applied=matched and runners=='yes'
    b01=b01 or {}
    applied01=b01.get('state')=='MATCH' and b01.get('rule_satisfied') is True and runners=='yes'
    rules=[name for name,on in (('b01',applied01),('b07',applied)) if on]
    tier='balk' if rules else raw
    source=('qwen_and_'+'_'.join(rules) if raw=='balk' else '_'.join(rules)+'_rule') if rules else 'qwen'
    gated=runners=='no' and tier!='normal'
    if runners=='no':tier='normal';source='runner_gate'
    return dict(tier=tier,qwen_tier=raw,decision_source=source,rule_b07_applied=applied,
                rule_b01_applied=applied01,applied_rules=rules,
                b01_no_ball_policy_applied=applied01 and bool((b01.get('no_ball_policy') or {}).get('matched')),
                rule_override=bool(rules) and raw!='balk',gated_by_runner=gated)
