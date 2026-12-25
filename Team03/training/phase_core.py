"""Label-blind hand-join episodes and tentative posture from cached 2D pose.

No detector inference, rule verdict, source class, human label or learned weights.
All thresholds are experimental. SET/WINDUP are unvalidated visual hypotheses.
"""
import copy
import numpy as np
from measurements import points, connected, measure, compact_measurements

VERSION = 'phase_v3.1'
DEFAULTS = dict(close_gap=.12, open_gap=.18, confirm_frames=3,
                transition_memory_frames=12, preparation_frames=12,
                foot_stable_range=.035, rocker_range=.065,
                knee_rise=.06, overhead_margin=.02, min_posture_frames=4,
                torso_upright_max_degrees=30., min_torso_body_height=.18,
                hand_torso_min=.10, hand_torso_max=1.10,
                hand_lateral_torso_max=.80, body_confirm_frames=3,
                max_prompt_episodes=4)


def blocks(rows, measured):
    out=[]; current=[]
    for i,r in enumerate(rows):
        if not r.get('pitcher'):
            if current: out.append(current); current=[]
            continue
        if current and not connected(rows[current[-1]],r,measured['time_unit']=='encoded_second',measured['config']):
            out.append(current); current=[]
        current.append(i)
    if current: out.append(current)
    return out


def _runs(indices):
    runs=[]
    for i in indices:
        if not runs or i!=runs[-1][-1]+1: runs.append([])
        runs[-1].append(i)
    return runs


def hand_episodes(rows, measured, cfg):
    """Hysteresis. Missing wrists break history, never imply hand separation."""
    episodes=[]
    for block_no,block in enumerate(blocks(rows,measured)):
        closed=[]; opened=[]; last_open=None; active=None
        for i in block:
            gap=measured['features'][i]['hand_gap']
            if gap is None:
                if active is not None: active.update(close_end=i-1,end_reason='wrists_missing')
                active=None; closed=[]; opened=[]; last_open=None
                continue
            if gap>=cfg['open_gap']:
                opened.append(i); closed=[]
                if len(opened)>=cfg['confirm_frames']:
                    last_open=i
                    if active is not None:
                        active.update(close_end=opened[0]-1,separation=opened[0],end_reason='hands_apart_candidate')
                        active=None
            elif gap<=cfg['close_gap']:
                closed.append(i); opened=[]
                if active is None and len(closed)>=cfg['confirm_frames']:
                    start=closed[0]
                    visible=last_open is not None and start-last_open<=cfg['transition_memory_frames']
                    active=dict(block=block_no,block_start=block[0],block_end=block[-1],join=start,
                        join_transition_observed=visible,left_censored=not visible,
                        separation=None,close_end=block[-1],end_reason='block_end')
                    episodes.append(active)
            else:
                closed=[]; opened=[]
        # Limit an episode's later action search to the next hand-join in its block.
    for n,e in enumerate(episodes):
        nxt=next((p for p in episodes[n+1:] if p['block']==e['block']),None)
        e['episode_end']=nxt['join']-1 if nxt else e['block_end']
        if e['end_reason']=='wrists_missing': e['episode_end']=min(e['episode_end'],e['close_end'])
    return episodes


def body_cue(row, cfg, confidence=.6):
    """Projected geometry only. Cannot resolve hands in FRONT versus BEHIND torso."""
    p=points(row,confidence)
    required=['left_wrist','right_wrist','left_shoulder','right_shoulder','left_hip','right_hip']
    result=dict(eligible=None,reason='missing_body_or_wrist_points',torso_angle_degrees=None,
        torso_body_height=None,hand_torso_positions=None,hand_lateral_torso_distances=None,
        front_of_body='UNOBSERVABLE_FROM_2D_POSE',legal_set_confirmed=False)
    if not all(k in p for k in required) or not row.get('pitcher'): return result
    shoulder=(p['left_shoulder']+p['right_shoulder'])/2; hip=(p['left_hip']+p['right_hip'])/2
    axis=hip-shoulder; length=float(np.linalg.norm(axis)); h=max(row['pitcher']['bbox'][3]-row['pitcher']['bbox'][1],1)
    result['torso_body_height']=length/h
    if length<=1 or axis[1]<=0:
        result['reason']='unreliable_torso_projection'; return result
    angle=float(np.degrees(np.arctan2(abs(axis[0]),axis[1])))
    along=[]; lateral=[]
    for side in ('left','right'):
        delta=p[side+'_wrist']-shoulder; t=float(np.dot(delta,axis)/(length*length))
        along.append(t); lateral.append(float(np.linalg.norm(delta-t*axis)/length))
    result.update(torso_angle_degrees=angle,hand_torso_positions=along,hand_lateral_torso_distances=lateral)
    if length/h<cfg['min_torso_body_height']:
        result['reason']='foreshortened_or_unreliable_torso'; return result
    if angle>cfg['torso_upright_max_degrees']:
        result.update(eligible=False,reason='bent_trunk_candidate'); return result
    if not all(cfg['hand_torso_min']<=t<=cfg['hand_torso_max'] for t in along):
        result.update(eligible=False,reason='hands_outside_projected_chest_abdomen_band'); return result
    if not all(d<=cfg['hand_lateral_torso_max'] for d in lateral):
        result.update(eligible=False,reason='hands_outside_projected_torso_corridor'); return result
    result.update(eligible=True,reason='upright_trunk_and_hands_in_projected_torso_band')
    return result


def readiness(rows, measured, episode, cfg):
    """Body entry can occur AFTER hand joining without another hand separation."""
    e=episode; cues={i:body_cue(rows[i],cfg,measured['config']['joint_conf']) for i in range(e['join'],e['close_end']+1)}
    good=[]
    for i,cue in cues.items():
        gap=measured['features'][i]['hand_gap']
        if cue['eligible'] is True and gap is not None and gap<=cfg['close_gap']: good.append(i)
    regions=[]
    for run in _runs(good):
        if len(run)<cfg['body_confirm_frames']: continue
        a,b=run[0],run[-1]
        joined_here=a==e['join'] and e['join_transition_observed']
        prior=list(range(a-cfg['body_confirm_frames'],a))
        # Missing points are UNKNOWN, never evidence of an outside->inside transition.
        entered_body=all(i in cues and cues[i]['eligible'] is False for i in prior)
        regions.append(dict(start=a,end=b,entry_observed=bool(joined_here or entered_body),
            entry_basis='visible_hand_join_in_body_band' if joined_here else 'body_enters_band_while_hands_joined' if entered_body else 'entry_unobserved',
            body_at_start=cues[a]))
    return dict(regions=regions,first_ready=regions[0]['start'] if regions else None,
        front_of_body='UNOBSERVABLE_FROM_2D_POSE',stop_used_for_readiness=False,
        unknown_body_frames=sum(v['eligible'] is None for v in cues.values()),
        rejected_body_frames=sum(v['eligible'] is False for v in cues.values()))


def posture_candidate(rows, measured, episode, cfg):
    """Does NOT use low-motion/stop existence to classify posture (B13 safeguard)."""
    e=episode; join=e['join']; features=measured['features']; conf=measured['config']['joint_conf']
    baseline=features[join]['knee_height']
    rises=[]
    for i in range(join,e['episode_end']+1):
        kh=features[i]['knee_height']
        if any(k in baseline and v-baseline[k]>=cfg['knee_rise'] for k,v in kh.items()): rises.append(i)
    knee=next((r[0] for r in _runs(rises) if len(r)>=2),None)
    action=min([v for v in (knee,e['separation']) if v is not None],default=None)
    end=action-1 if action is not None else e['close_end']
    start=max(e['block_start'],join-cfg['preparation_frames'])
    sample_indices=list(range(start,end+1))
    required=['left_ankle','right_ankle','left_hip','right_hip','left_wrist','right_wrist','left_shoulder','right_shoulder']
    feet=[]; overhead=[]; usable=[]
    for i in sample_indices:
        r=rows[i]; p=points(r,conf)
        if not all(k in p for k in required): continue
        h=max(r['pitcher']['bbox'][3]-r['pitcher']['bbox'][1],1)
        hip=(p['left_hip']+p['right_hip'])/2
        feet.append([(p[s+'_ankle']-hip)/h for s in ('left','right')]); usable.append(i)
        wrist=(p['left_wrist']+p['right_wrist'])/2
        shoulder=(p['left_shoulder']+p['right_shoulder'])/2
        overhead.append(bool(wrist[1]<shoulder[1]-cfg['overhead_margin']*h))
    ranges=None
    if feet:
        arr=np.asarray(feet)
        ranges=[float(np.linalg.norm(np.ptp(arr[:,s,:],axis=0))) for s in (0,1)]
    complete=len(usable)==len(sample_indices) and len(usable)>=cfg['min_posture_frames']
    status='UNKNOWN'; reasons=[]
    if not e['join_transition_observed']: reasons.append('hand_join_transition_not_observed')
    if not complete: reasons.append('insufficient_contiguous_feet_and_arms')
    if e['join_transition_observed'] and complete:
        rocker=max(ranges)>=cfg['rocker_range']
        high=sum(overhead)>=cfg['confirm_frames']
        if rocker and high:
            status='WINDUP'; reasons=['preparatory_foot_displacement_and_elevated_hands']
        else: reasons=['ambiguous_preparation_pattern']
    # SET requires body-qualified preparation. WINDUP remains a separate branch.
    set_ranges=None; set_region=None
    if status!='WINDUP':
        for region in e['readiness']['regions']:
            last=min(region['end'],end)
            if not region['entry_observed'] or last-region['start']+1<cfg['min_posture_frames']: continue
            if ranges and max(ranges)>=cfg['rocker_range']: continue
            local=[]
            for i in range(region['start'],last+1):
                pp=points(rows[i],conf)
                if not all(s+'_'+joint in pp for s in ('left','right') for joint in ('ankle','hip')): break
                hh=max(rows[i]['pitcher']['bbox'][3]-rows[i]['pitcher']['bbox'][1],1)
                pelvis=(pp['left_hip']+pp['right_hip'])/2
                local.append([(pp[s+'_ankle']-pelvis)/hh for s in ('left','right')])
            else:
                arr=np.asarray(local)
                set_ranges=[float(np.linalg.norm(np.ptp(arr[:,s,:],axis=0))) for s in (0,1)]
                if max(set_ranges)<=cfg['foot_stable_range']:
                    status='SET'; reasons=['body_qualified_joined_hands_and_stable_preparation_feet']; set_region=region['start']; break
        if status=='UNKNOWN' and not e['readiness']['regions']: reasons.append('no_upright_torso_band_preparation_observed')
    return dict(candidate=status,validated=False,method='2D_preparation_heuristic_not_legal_posture_classifier',
        reasons=reasons,preparation_start=start,preparation_end=end,usable_frames=len(usable),
        foot_range_body_heights=ranges,set_foot_range_body_heights=set_ranges,set_ready_start=set_region,
        overhead_frames=sum(overhead),knee_lift=knee,
        main_action_start=action,stop_used_for_posture=False)


def analyse(rows, measured=None, config=None):
    measured=measured or measure(rows)
    cfg={**DEFAULTS,**(config or {})}; episodes=hand_episodes(rows,measured,cfg)
    seconds=measured['time_unit']=='encoded_second'; lookback=measured['config']['lookback']
    all_gated=[]
    for e in episodes:
        e['readiness']=readiness(rows,measured,e,cfg)
        e['posture']=posture_candidate(rows,measured,e,cfg)
        boundary=e['posture']['main_action_start']
        # A complete speed-fit window must lie AFTER the observed join.
        last=min(e['close_end'],boundary-1 if boundary is not None else e['close_end'])
        gated=[]
        windows=[]
        for region in e['readiness']['regions']:
            if not region['entry_observed']: continue
            first=region['start']+lookback-1; stop=min(last,region['end'])
            if first>stop: continue
            windows.append([first,stop])
            for run in measured['low_motion_runs']:
                a=max(first,run['start']); b=min(stop,run['end'])
                if b<a: continue
                duration=rows[b]['timestamp_s']-rows[a]['timestamp_s'] if seconds else None
                if (seconds and duration<measured['config']['min_low_seconds']) or (not seconds and b-a+1<measured['config']['min_low_frames']): continue
                v=dict(start=a,end=b,start_frame=rows[a]['source_frame_index_zero_based'],
                    end_frame=rows[b]['source_frame_index_zero_based'],frames=b-a+1,duration_encoded_s=duration)
                gated.append(v); all_gated.append(v)
        e['pre_action_low_motion_runs']=gated
        e['eligible_measurement_windows']=windows
        # Readiness is detected without requiring a low-motion fit or a stop.
        e['window_observed']=bool(boundary is not None and any(r['entry_observed'] and r['start']<=last for r in e['readiness']['regions']))
        e['no_detected_stop_is_not_proof']=True
        # B01 cues: changes AFTER join, separate from pre-action B13 stop evidence.
        e['post_join_transitions']=[]
        focus=e['readiness']['first_ready']
        if focus is None and e['posture']['candidate']=='WINDUP': focus=e['join']
        for run in measured['low_motion_runs']:
            if focus is not None and focus+lookback-1<=run['end']<e['episode_end']:
                e['post_join_transitions'].append(dict(low_end=run['end'],next_motion=run['end']+1))
    retained=sum(any(g['start']<=r['end'] and g['end']>=r['start'] for g in all_gated) for r in measured['low_motion_runs'])
    return dict(version=VERSION,config=cfg,episodes=episodes,gated_low_motion_runs=all_gated,
        ignored_low_motion_count=len(measured['low_motion_runs'])-retained,
        source_frames=len(rows),legal_verdict_produced=False,
        note='Hand joining, torso-band location and upright projection establish only a preparation candidate. Front/back is unobservable from these 2D coordinates. No detected stop does not prove B13.')


def select(rows, measured, analysis, count=10):
    valid=[i for i,r in enumerate(rows) if r.get('pitcher')]
    if len(valid)<max(12,count): raise ValueError('Too few pitcher observations; no silent cohort reduction')
    selected={}; valid_set=set(valid)
    def add(i,reason):
        if i in valid_set and len(selected)<count: selected.setdefault(i,reason)
    add(valid[0],'timeline start'); add(valid[-1],'timeline end')
    episodes=analysis['episodes']
    # Round robin across episodes; prioritize post-join low->motion boundary.
    lists=[]
    for e in episodes:
        ready=e['readiness']['first_ready']
        candidates=[(ready,'upright torso-band preparation candidate')] if ready is not None else [(e['join'],'unqualified hand-join context')]
        for t in e['post_join_transitions']:
            candidates += [(t['low_end'],'post-join low-motion end'),(t['next_motion'],'post-join motion candidate')]
        action=e['posture']['main_action_start']
        if action is not None: candidates += [(action,'main action candidate'),(max(e['join'],action-1),'pre-action context')]
        candidates += [(max(e['block_start'],(ready if ready is not None else e['join'])-1),'pre-preparation context')]
        if e['posture']['knee_lift'] is not None: candidates.append((e['posture']['knee_lift'],'knee rise candidate'))
        lists.append(candidates)
    # Reserve two coverage slots: action follow-through remains visible.
    level=0
    while len(selected)<max(2,count-2) and any(level<len(v) for v in lists):
        for candidates in lists:
            if level<len(candidates) and len(selected)<count-2: add(*candidates[level])
        level+=1
    # First fill largest uncovered gaps, not dozens of adjacent early frames.
    while len(selected)<count:
        i=max((i for i in valid if i not in selected),key=lambda i:min(abs(i-j) for j in selected))
        add(i,'timeline coverage')
    return sorted(selected.items())


def public_context(rows, analysis):
    def frame(i): return rows[i]['source_frame_index_zero_based'] if i is not None else None
    episodes=[]
    for e in analysis['episodes'][:analysis['config']['max_prompt_episodes']]:
        p=e['posture']
        episodes.append(dict(hand_join_frame=frame(e['join']),join_transition_observed=e['join_transition_observed'],
            left_censored=e['left_censored'],hand_separation_candidate_frame=frame(e['separation']),
            posture_candidate=p['candidate'],posture_validated=False,posture_reasons=p['reasons'],
            main_action_candidate_frame=frame(p['main_action_start']),knee_lift_candidate_frame=frame(p['knee_lift']),
            preparation_foot_range_body_heights=p['foot_range_body_heights'],
            set_preparation_foot_range_body_heights=p['set_foot_range_body_heights'],
            set_ready_frame=frame(e['readiness']['first_ready']),
            body_qualified_regions=[dict(start_frame=frame(r['start']),end_frame=frame(r['end']),
                entry_observed=r['entry_observed'],entry_basis=r['entry_basis'],body_at_start=r['body_at_start']) for r in e['readiness']['regions'][:4]],
            front_of_body='UNOBSERVABLE_FROM_2D_POSE',
            pre_action_window_observed=e['window_observed'],
            post_join_pre_action_low_motion=[{k:v for k,v in r.items() if k not in ('start','end')} for r in e['pre_action_low_motion_runs']],
            post_join_motion_candidates=[dict(low_end_frame=frame(t['low_end']),next_motion_frame=frame(t['next_motion'])) for t in e['post_join_transitions'][:4]]))
    return dict(version=VERSION,episodes=episodes,total_episodes=len(analysis['episodes']),
        omitted_episodes=max(0,len(analysis['episodes'])-len(episodes)),thresholds=analysis['config'],
        interpretation='Visual hypotheses, not a legal SET/WINDUP decision. Joined hands must also occupy a projected shoulder-to-hip band with a near-upright torso before counting a SET preparation window. 2D pose does NOT establish whether hands are in front or behind the body. Camera tilt/foreshortening may mislead. Missing/ambiguous preparation stays UNKNOWN, not NOT_BALK. No detected stop does not prove absence. B13 also requires a home pitch; pickoff is not inferred here.',
        stop_used_for_posture=False,stop_threshold_is_legal_minimum=False)


def new_measurements(rows, measured, analysis, summary_anchors):
    # Preserve all numerical observations but identify WHICH low-motion runs are eligible.
    result=compact_measurements(rows,measured,summary_anchors)
    eligible=set()
    for e in analysis['episodes']:
        for start,end in e['eligible_measurement_windows']:
            eligible.update(rows[i]['source_frame_index_zero_based'] for i in range(start,end+1))
    for a in result['anchors']:
        a.pop('selection_reason',None)
        a['raw_low_motion_candidate']=a['low_motion_candidate']
        a['post_join_pre_action_eligible']=a['frame'] in eligible
        a['low_motion_candidate']=a['low_motion_candidate'] and a['post_join_pre_action_eligible']
        a['raw_knee_rise_from_previous_low']=a.pop('knee_rise_from_previous_low')
    result['low_motion_runs']=[{k:v for k,v in r.items() if k not in ('start','end')} for r in analysis['gated_low_motion_runs'][:12]]
    result['low_motion_run_count']=len(analysis['gated_low_motion_runs'])
    result['low_motion_scope']='after_observed_body_qualified_joined_hands_entry_before_main_action_candidate_only'
    result['phase_context']=public_context(rows,analysis)
    result['posture']='heuristic_candidates_in_phase_context_not_verified'
    return result
