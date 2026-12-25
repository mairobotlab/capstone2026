"""User-requested demo policy: after pitch start, no detected ball -> B01.

This intentionally treats detector absence as a decision trigger. It does not
establish that the pitcher failed to deliver, and can flag ordinary pitches.
The original pose-abort evidence remains separate and unchanged.
"""
import copy
import b07_rules as B

VERSION='user_no_ball_after_start_v1'
DEFAULTS=dict(no_ball_enabled=True,no_ball_window_s=2.,no_ball_confidence=.25,
              no_ball_min_followup_frames=3)


def valid_ball(d,confidence):
    box=d.get('bbox');c=d.get('confidence')
    return (B.number(c) and c>=confidence and isinstance(box,(list,tuple)) and len(box)==4
            and all(B.number(v) for v in box) and box[2]>box[0] and box[3]>box[1])


def apply(rows,phase,b07,b01,config=None):
    cfg={**DEFAULTS,**{k:v for k,v in (config or {}).items() if k in DEFAULTS}}
    if not isinstance(cfg['no_ball_enabled'],bool) or not B.number(cfg['no_ball_window_s']) or cfg['no_ball_window_s']<=0 or not 0<=cfg['no_ball_confidence']<=1 or cfg['no_ball_min_followup_frames']<1:
        raise ValueError('Invalid B01 no-ball policy configuration')
    result=copy.deepcopy(b01)
    policy=dict(version=VERSION,enabled=cfg['no_ball_enabled'],config=cfg,state='DISABLED',
                matched=False,events=[],basis='user_requested_detector_absence_policy',
                actual_no_throw_confirmed=False,official_rule_verified=False,
                plate_contact_required=False,missing_ball_used_as_trigger=True)
    result['no_ball_policy']=policy
    if not cfg['no_ball_enabled']:return result
    starts={}
    for event in b07.get('events',[]):
        starts.setdefault(event['onset_index'],[]).append('independent_pitch_start')
    for e in phase.get('episodes',[]):
        i=(e.get('posture') or {}).get('main_action_start')
        if isinstance(i,int) and not isinstance(i,bool) and 0<=i<len(rows):
            starts.setdefault(i,[]).append('phase_main_action_start')
    bc={**B.DEFAULTS,**b07.get('config',{})}
    for i,sources in sorted(starts.items()):
        if not 0<=i<len(rows):continue
        row=rows[i];t0=row.get('timestamp_s')
        hit=dict(onset=B.stamp(row),sources=sources,state='UNKNOWN',end=None,
                 ball_frames=0,observed_frames=0,window_complete=False,reason='missing_time_or_pitcher')
        policy['events'].append(hit)
        if not B.number(t0) or not row.get('pitcher'):continue
        window=[];broken=False
        for j in range(i+1,len(rows)):
            t=rows[j].get('timestamp_s')
            if not B.number(t) or not B.connected(rows[j-1],rows[j],bc):broken=True;break
            if t-t0>cfg['no_ball_window_s']+1e-9:
                hit['window_complete']=True;break
            window.append(j)
            if t-t0>=cfg['no_ball_window_s']-1e-9:hit['window_complete']=True;break
        if window:
            hit.update(end=B.stamp(rows[window[-1]]),observed_frames=len(window),
                observed_window_s=rows[window[-1]]['timestamp_s']-t0,
                ball_frames=sum(any(valid_ball(d,cfg['no_ball_confidence']) for d in (rows[j].get('ball_detections') or [])) for j in window))
        if hit['ball_frames']:
            hit.update(state='NO_MATCH',reason='ball_detected_after_start')
        elif broken:
            hit['reason']='observation_or_scene_discontinuity'
        elif len(window)<cfg['no_ball_min_followup_frames']:
            hit['reason']='too_few_followup_frames'
        else:
            # A clip shorter than two seconds uses its actual available tail.
            hit.update(state='MATCH',reason='no_ball_detections_in_followup_window')
    matches=[e for e in policy['events'] if e['state']=='MATCH']
    policy.update(matched=bool(matches),state='MATCH' if matches else 'UNKNOWN' if not policy['events'] or any(e['state']=='UNKNOWN' for e in policy['events']) else 'NO_MATCH')
    result['pose_rule_satisfied']=b01.get('rule_satisfied',False)
    result['policy_match_count']=len(matches)
    if matches:
        result['state']='MATCH';result['rule_satisfied']=True
    result['final_match_count']=result.get('match_count',0)+len(matches)
    result['scope']='pose_abort_return_or_user_no_ball_policy'
    return result
