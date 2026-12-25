"""Prioritize complete local event contexts before uncertain preparation entries.

Consumes only cached observations and label-blind v3.1 measurements/phase analysis.
Does not produce a balk verdict, relabel source clips or modify Qwen measurements.
"""
import math
from measurements import connected

VERSION='selection_v3.2'


def motion_quality(feature,cfg,time_unit):
    residual=feature.get('residual')
    if residual is None or not math.isfinite(residual) or residual>cfg['residual_limit']:
        return 'UNKNOWN_FIT_QUALITY'
    limit=cfg['low_motion_per_second'] if time_unit=='encoded_second' else cfg['low_motion_per_source_frame']
    speeds=feature.get('group_speed',{})
    values=[v for v in speeds.values() if v is not None and math.isfinite(v)]
    if any(v>limit for v in values): return 'OBSERVED_ABOVE_LOW_MOTION_THRESHOLD'
    if any(speeds.get(g) is None or not math.isfinite(speeds[g]) for g in ('torso','arms','legs')): return 'UNKNOWN_MISSING_JOINTS'
    return 'NO_ABOVE_THRESHOLD_MOTION'


def candidate_groups(rows,measured,analysis):
    cfg=measured['config']; seconds=measured['time_unit']=='encoded_second'
    groups=[]; seen=set()
    for epno,e in enumerate(analysis['episodes']):
        observed_regions=[r for r in e['readiness']['regions'] if r['entry_observed']]
        specs=[('post_low_motion_boundary',t['next_motion'],t['low_end']) for t in e['post_join_transitions']]
        action=e['posture']['main_action_start']
        if action is not None: specs.append(('main_action_candidate',action,action-1))
        for kind,center,before in specs:
            key=(kind,center)
            if key in seen: continue
            seen.add(key)
            context=[before,center,center+1]
            observed_entry=any(r['start']<=center for r in observed_regions)
            quality=motion_quality(measured['features'][center],cfg,measured['time_unit'])
            if kind=='main_action_candidate': priority=0 if observed_entry else 3
            elif observed_entry: priority=1 if quality=='OBSERVED_ABOVE_LOW_MOTION_THRESHOLD' else 2
            else: priority=4 if quality=='OBSERVED_ABOVE_LOW_MOTION_THRESHOLD' else 5
            usable=all(e['block_start']<=i<=e['block_end'] and 0<=i<len(rows) and rows[i].get('pitcher') for i in context)
            if usable:
                usable=all(connected(rows[a],rows[b],seconds,cfg) for a,b in zip(context,context[1:]))
            groups.append(dict(kind=kind,episode_index=epno,center=center,indices=context,
                frames=[rows[i]['source_frame_index_zero_based'] if 0<=i<len(rows) else None for i in context],
                entry_observed=observed_entry,motion_quality=quality,priority=priority,
                usable=bool(usable),candidate_is_verified_motion=False,
                interpretation='Review context only; missing joints or a low-motion boundary do not prove movement or a rule violation.'))
    return sorted(groups,key=lambda g:(g['priority'],g['center'],g['kind']))


def select(rows,measured,analysis,count=10):
    if type(count) is not int or count<3: raise ValueError('At least 3 frame slots required')
    valid=[i for i,r in enumerate(rows) if r.get('pitcher')]
    if len(valid)<max(12,count): raise ValueError('Too few pitcher observations; no silent cohort reduction')
    valid_set=set(valid); chosen={}
    def add(i,why):
        if i in valid_set and len(chosen)<count: chosen.setdefault(i,why)
    add(valid[0],'timeline start'); add(valid[-1],'timeline end')
    observed_entries=sorted({r['start'] for e in analysis['episodes'] for r in e['readiness']['regions'] if r['entry_observed']})
    # Reserve one preparation anchor when enough slots remain for a complete context group.
    if observed_entries and count>=6: add(observed_entries[0],'observed preparation entry')
    groups=candidate_groups(rows,measured,analysis)
    for group in groups:
        if not group['usable']:
            group['allocation']='unavailable_or_crosses_observation_boundary'; continue
        missing=[i for i in group['indices'] if i not in chosen]
        if len(missing)>count-len(chosen):
            group['allocation']='insufficient_remaining_budget'; continue
        prefix=group['kind']+'; '+group['motion_quality']
        for i,position in zip(group['indices'],['before','candidate','after']): add(i,prefix+'; '+position)
        group['allocation']='complete_context_selected'
    # Ambiguous repeated hand joins never consume mandatory event-context slots.
    while len(chosen)<count:
        i=max((i for i in valid if i not in chosen),key=lambda i:min(abs(i-j) for j in chosen))
        add(i,'timeline coverage')
    selected=set(chosen)
    for g in groups:
        g['selected_flags']=[i in selected for i in g['indices']]
        g['all_context_selected']=g['usable'] and all(g['selected_flags'])
    audit=dict(version=VERSION,requested_count=count,selected_count=len(chosen),groups=groups,
        observed_entry_frames=[rows[i]['source_frame_index_zero_based'] for i in observed_entries],
        complete_context_count=sum(g['all_context_selected'] for g in groups),
        omitted_context_count=sum(g['usable'] and not g['all_context_selected'] for g in groups),
        unobservable_context_count=sum(not g['usable'] for g in groups),
        labels_used=False,scope='Frame selection only; no change to v3.1 numerical inputs, prompts, labels or thresholds.')
    return sorted(chosen.items()),audit
