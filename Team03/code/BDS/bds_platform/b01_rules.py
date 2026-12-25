"""Positive pose evidence of an aborted start; a missing ball is never evidence.

Supported leg lift -> return to the initial stance and arm pose, while the
support foot stays on the plate and both arms remain visible without a throwing
swing. A mere pause at leg lift is insufficient. This is a narrow 2D research
heuristic, not a classifier for every B01 action (or every legal pickoff).
"""
import math
import b07_rules as B

VERSION='b01_abort_return_v1'
DEFAULTS=dict(return_tolerance=.025,arm_still_limit=.06,
    support_drift=.025,return_seconds=.20,return_frames=6,
    max_event_seconds=4.,max_event_frames=120,max_pose_step=.07)
ARMS=[s+'_'+j for s in B.SIDES for j in ('shoulder','elbow','wrist')]
BODY=B.LOWER+ARMS


def evaluate(rows,features,b07=None,config=None):
    source=b07 if b07 is not None else B.evaluate(rows,features)
    cfg={**DEFAULTS,**(config or {})};bcfg=source.get('config') or B.DEFAULTS
    if len(rows)!=len(features) or any(r['source_frame_index_zero_based']!=f['frame'] for r,f in zip(rows,features)):
        raise ValueError('B01 observation/measurement frame mismatch')
    if cfg['return_seconds']<=0 or cfg['return_frames']<3 or cfg['max_event_seconds']<=cfg['return_seconds']:
        raise ValueError('Invalid B01 timing configuration')
    poses=[B.snapshot(r,bcfg) for r in rows];events=[]
    for start in source.get('events',[]):
        i=start['onset_index'];base_end=i-1
        n=bcfg['baseline_frames'];indices=list(range(base_end-n+1,base_end+1))
        result=dict(onset=start['onset'],confirmed=start['confirmed'],state='UNKNOWN',
                    reason='incomplete_pose_evidence',return_start=None,return_end=None,
                    missing_ball_used_as_evidence=False)
        events.append(result)
        if not indices or indices[0]<0 or not all(poses[j] and all(k in poses[j] for k in BODY) for j in indices):continue
        base=B.reference([poses[j] for j in indices])
        side=start['leg']['side'];support='right' if side=='left' else 'left'
        result['support_side']=support
        returned=[];lift_seen=False;last=poses[base_end];block_reason=None
        t0=rows[i].get('timestamp_s')
        for j in range(i,len(rows)):
            t=rows[j].get('timestamp_s')
            if B.number(t0) and B.number(t):
                if t-t0>cfg['max_event_seconds']:block_reason='return_not_observed_in_window';break
            elif j-i>=cfg['max_event_frames']:block_reason='return_not_observed_in_window';break
            p=poses[j]
            if not B.connected(rows[j-1],rows[j],bcfg) or p is None or not all(k in p for k in BODY):
                block_reason='pose_gap_or_scene_change';break
            # A jump may hide a throw even when individual joint confidence is high.
            if max(math.dist(last[k],p[k]) for k in BODY)>cfg['max_pose_step']:
                block_reason='pose_jump';break
            last=p
            if features[j].get('ball_separation_candidate'):
                block_reason='ball_separation_observed_before_return';break
            if max(math.dist(base[k],p[k]) for k in ARMS)>cfg['arm_still_limit']:
                block_reason='arm_action_requires_visual_review';break
            if math.dist(base[support+'_ankle'],p[support+'_ankle'])>cfg['support_drift']:
                block_reason='support_foot_moved_or_stepoff';break
            if rows[j]['source_frame_index_zero_based']>=start['confirmed']['frame']:lift_seen=True
            is_return=lift_seen and B.grounded(p) and all(math.dist(base[k],p[k])<=cfg['return_tolerance'] for k in BODY)
            if is_return:returned.append(j)
            else:returned=[]
            enough=False
            if returned:
                a=returned[0];ta=rows[a].get('timestamp_s')
                enough=(t-ta>=cfg['return_seconds']-1e-9) if B.number(ta) and B.number(t) else len(returned)>=cfg['return_frames']
            if not enough:continue
            result.update(return_start=B.stamp(rows[a]),return_end=B.stamp(rows[j]),
                reason='supported_lift_returned_without_arm_delivery',pose_abort_observed=True,
                ball_visibility_required=False)
            samples=start.get('foot_samples',[])
            # An off-plate start belongs to B07. For B01 require the inferred
            # support/pivot side touching the stable plate throughout the event.
            contact_ok=len(samples)>=bcfg['off_min_frames'] and all(s.get('valid') and s.get(support+'_gap') is not None and s[support+'_gap']<=bcfg['contact_margin'] for s in samples)
            plate0=samples[-1]['plate_bbox'] if samples else None
            if contact_ok:
                for k in range(i,j+1):
                    ft=B.feet_at(rows[k],features[k],bcfg)
                    h=rows[k]['pitcher']['bbox'][3]-rows[k]['pitcher']['bbox'][1]
                    if not ft['valid'] or ft[support+'_gap']>bcfg['contact_margin']:
                        contact_ok=False;break
                    box=ft['plate_bbox']
                    if max(abs(v-w) for v,w in zip(box,plate0))/h>.035:contact_ok=False;break
            result['state']='MATCH' if contact_ok and start['state']=='NO_MATCH' else 'UNKNOWN'
            if result['state']=='UNKNOWN':result['reason']='pose_abort_observed_but_plate_contact_unverified'
            break
        else:block_reason='clip_ended_before_return_confirmation'
        if result['return_end'] is None and block_reason:result['reason']=block_reason
    matches=[x for x in events if x['state']=='MATCH']
    return dict(version=VERSION,clause='6.02(a)(1)',state='MATCH' if matches else 'UNKNOWN',
        rule_satisfied=bool(matches),events=events,match_count=len(matches),frames_scanned=len(rows),
        hand_join_required=False,ball_visibility_required=False,missing_ball_means_no_throw=False,
        requires_runner=True,config=cfg,physical_contact_verified=False,motion_classifier_validated=False,
        scope='supported_leg_lift_then_return_without_arm_delivery')
