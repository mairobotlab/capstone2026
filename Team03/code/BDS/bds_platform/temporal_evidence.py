"""Label-free post-join chronology from cached all-frame observations."""
import copy
import json
import math
from pathlib import Path

VERSION = 'post_join_sequence_v1'
VIEW = 'motion_sequence'
MAX_IMAGES = 24
PIXEL_BUDGET = 65536
GROUPS = ('torso', 'arms', 'legs')


def number(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def stamp(rows, i):
    return dict(frame=rows[i]['source_frame_index_zero_based'], time_s=rows[i].get('timestamp_s'))


def continuous(a, b):
    pa, pb = a.get('pitcher'), b.get('pitcher')
    if not pa or not pb or pa.get('track_id') is None or pa.get('track_id') != pb.get('track_id'):
        return False
    if a.get('scene_id') != b.get('scene_id') or b.get('scene_change_suspected'):
        return False
    if a.get('camera_id') != b.get('camera_id') or b['source_frame_index_zero_based'] != a['source_frame_index_zero_based'] + 1:
        return False
    ta, tb = a.get('timestamp_s'), b.get('timestamp_s')
    return number(ta) and number(tb) and 0 < tb-ta <= .15


def blocks(rows):
    result = []
    for i, row in enumerate(rows):
        if not row.get('pitcher') or not number(row.get('timestamp_s')):
            continue
        if not result or result[-1][-1] != i-1 or not continuous(rows[i-1], row):
            result.append([])
        result[-1].append(i)
    return result


def runs(indices):
    out = []
    for i in indices:
        if not out or i != out[-1][-1]+1:
            out.append([])
        out[-1].append(i)
    return out


def analyse(rows, measured, phase, budget=MAX_IMAGES):
    if not 6 <= budget <= MAX_IMAGES:
        raise ValueError('Motion sequence image budget must be 6..24')
    features = measured['features']
    if len(rows) != len(features) or any(r['source_frame_index_zero_based'] != f['frame'] for r, f in zip(rows, features)):
        raise ValueError('Observation/measurement frame mismatch')
    if any(b['source_frame_index_zero_based'] <= a['source_frame_index_zero_based'] for a,b in zip(rows,rows[1:])):
        raise ValueError('Observation frame order must be strictly increasing')
    cfg = measured['config']; threshold = cfg['low_motion_per_second']; min_stop = cfg['min_low_seconds']
    if measured['time_unit'] != 'encoded_second':
        raise ValueError('Motion sequence requires encoded timestamps; cannot infer 0.2 seconds without FPS')
    groups = []
    for block in blocks(rows):
        episodes = [e for e in phase.get('episodes', []) if e['join'] in block]
        if not episodes:
            continue
        join = min(e['join'] for e in episodes)
        start = next(i for i in block if rows[i]['timestamp_s'] >= rows[join]['timestamp_s']-.3)
        # Do NOT stop at first movement or rejoin: preserve later restart and delivery.
        end = block[-1]
        first_fit = join + cfg.get('lookback', 3)-1
        valid = [i for i in range(max(start, first_fit), end+1)
                 if all(number(features[i]['group_speed'].get(g)) for g in GROUPS)
                 and number(features[i].get('residual')) and features[i]['residual'] <= cfg['residual_limit']]
        low = runs([i for i in valid if all(features[i]['group_speed'][g] <= threshold for g in GROUPS)])
        moving = [r for r in runs([i for i in valid if any(features[i]['group_speed'][g] > threshold for g in GROUPS)]) if len(r) >= 2]
        first = moving[0][0] if moving else None
        low_after = [r for r in low if first is not None and r[0] > first and rows[r[-1]]['timestamp_s']-rows[r[0]]['timestamp_s'] >= min_stop-1e-9]
        actions = sorted(set(e['posture']['main_action_start'] for e in episodes if e.get('posture', {}).get('main_action_start') is not None))
        # Wrist speed is only a candidate landmark; it is not proof of a throw.
        wrist = [(max([features[i].get('joint_speed', {}).get(s+'_wrist', 0) or 0 for s in ('left', 'right')]), i)
                 for i in range(join, end+1)]
        peak = max(wrist)[1] if wrist and max(wrist)[0] > 0 else None
        releases = [i for i in range(join, end+1) if features[i].get('ball_separation_candidate')]
        priorities = [(join, 'hand_join_candidate'), (start, 'pre_join_context'), (end, 'observed_sequence_end')]
        if first is not None: priorities.append((first, 'first_motion_candidate'))
        if low_after:
            priorities += [(low_after[0][0], 'low_motion_after_first_movement_start'), (low_after[0][-1], 'low_motion_after_first_movement_end')]
            if low_after[0][-1] < end: priorities.append((low_after[0][-1]+1, 'after_low_motion_context'))
        if actions: priorities.append((actions[-1], 'last_phase_action_candidate'))
        if peak is not None: priorities.append((peak, 'wrist_speed_peak_candidate'))
        for r in low:
            priorities += [(r[0], 'low_motion_candidate_start'), (r[-1], 'low_motion_candidate_end')]
        for r in moving: priorities += [(r[0], 'motion_candidate_start'), (r[-1], 'motion_candidate_end')]
        for i in releases[:4]: priorities.append((i, 'ball_separation_candidate'))
        for e in episodes[1:]: priorities.append((e['join'], 'later_hand_join_candidate'))
        def spans(rs):
            return [dict(start=stamp(rows, r[0]), end=stamp(rows, r[-1]), frames=len(r),
                         duration_s=round(rows[r[-1]]['timestamp_s']-rows[r[0]]['timestamp_s'], 6),
                         meets_experimental_duration=rows[r[-1]]['timestamp_s']-rows[r[0]]['timestamp_s'] >= min_stop-1e-9) for r in rs]
        context = dict(start=stamp(rows, start), end=stamp(rows, end), hand_join=stamp(rows, join),
            hand_join_entry_observed=episodes[0].get('join_transition_observed', False),
            left_censored=episodes[0].get('left_censored', True),
            first_motion=stamp(rows, first) if first is not None else None,
            phase_action_candidates=[stamp(rows, i) for i in actions[:8]],
            wrist_peak_candidate=stamp(rows, peak) if peak is not None else None,
            low_motion_runs=spans(low)[:16], omitted_low_motion_runs=max(0, len(low)-16),
            motion_runs=spans(moving)[:16], omitted_motion_runs=max(0, len(moving)-16),
            invalid_motion_measurement_frames=max(0,end-max(start, first_fit)+1)-len(valid),
            endpoint_basis='end_of_same_continuous_observation_block; actual_delivery_not_confirmed')
        groups.append(dict(start=start, end=end, priorities=priorities, context=context))
    total = len(groups); groups = groups[:min(3, budget//6)]
    if not groups:
        return dict(version=VERSION, windows=[], selected=[], all_frames_measured=True,
                    no_window_reason='no_timestamped_continuous_hand_join_window', omitted_windows=total)
    selected = [{} for g in groups]
    quotas = [budget//len(groups)+(k < budget % len(groups)) for k in range(len(groups))]
    for k, g in enumerate(groups):
        pool = list(range(g['start'], g['end']+1)); quota = min(quotas[k], len(pool))
        for i, reason in g['priorities']:
            if g['start'] <= i <= g['end'] and len(selected[k]) < quota:
                selected[k].setdefault(i, reason)
        while len(selected[k]) < quota:
            i = max((x for x in pool if x not in selected[k]), key=lambda x: min(abs(rows[x]['timestamp_s']-rows[y]['timestamp_s']) for y in selected[k]))
            selected[k][i] = 'temporal_coverage'
        seq = sorted(selected[k]); ctx = g['context']; ctx['window_id'] = k
        ctx['selected_frames'] = [stamp(rows, i) for i in seq]
        ctx['max_sample_gap_s'] = round(max((rows[b]['timestamp_s']-rows[a]['timestamp_s'] for a,b in zip(seq,seq[1:])), default=0), 6)
        ctx['sampling_is_contiguous'] = all(b == a+1 for a,b in zip(seq,seq[1:]))
    picks = [dict(index=i, window_id=k, reason=reason, **stamp(rows, i),
                  group_speed=features[i]['group_speed']) for k, seq in enumerate(selected) for i, reason in sorted(seq.items())]
    return dict(version=VERSION, windows=[g['context'] for g in groups], selected=picks,
        omitted_windows=total-len(groups), all_frames_measured=True,
        thresholds=dict(group_speed=threshold, residual=cfg['residual_limit'], simultaneous_low_seconds=min_stop),
        actual_playback_speed_verified=False, legal_verdict_produced=False)


def augment(packet, rows, measured, phase, job_dir, assumptions, budget=MAX_IMAGES):
    import cv2
    job = Path(job_dir); result = copy.deepcopy(packet); analysis = analyse(rows, measured, phase, budget)
    folder = job/'packets/clip/motion_sequence'; folder.mkdir(parents=True, exist_ok=True)
    windows = analysis['windows']; bounds = {}
    by_frame = {r['source_frame_index_zero_based']: i for i,r in enumerate(rows)}
    # Fixed crop per window: avoid crop jitter/scale changes masquerading as motion.
    for w in windows:
        a,b = by_frame[w['start']['frame']],by_frame[w['end']['frame']]
        boxes = [r['pitcher']['bbox'] for r in rows[a:b+1]]
        heights = [box[3]-box[1] for box in boxes]; pad = max(heights)*.12
        bounds[w['window_id']] = [min(x[0] for x in boxes)-pad, min(x[1] for x in boxes)-pad,
                                   max(x[2] for x in boxes)+pad, max(x[3] for x in boxes)+pad]
    wanted = {p['frame']: p for p in analysis['selected']}; cap = cv2.VideoCapture(str(job/'data/media/clip.mp4')); index=0
    if not cap.isOpened(): raise ValueError('Cannot open original prepared video for temporal frames')
    try:
        while wanted:
            ok, frame = cap.read()
            if not ok: break
            if index in wanted:
                p = wanted.pop(index); h,w=frame.shape[:2]; box=bounds[p['window_id']]
                x1,y1,x2,y2=max(0,int(box[0])),max(0,int(box[1])),min(w,int(math.ceil(box[2]))),min(h,int(math.ceil(box[3])))
                if x2 <= x1 or y2 <= y1: raise ValueError('Invalid temporal pitcher crop')
                path=folder/f'f{index:07d}.jpg'
                if not cv2.imwrite(str(path),frame[y1:y2,x1:x2]): raise ValueError('Temporal image write failed')
                result['images'].append(dict(path=path.relative_to(job/'packets').as_posix(),view=VIEW,frame=index,time_s=p['time_s'],window_id=p['window_id'],
                    caption=f"Motion window {p['window_id']}; frame {index}; encoded_time={p['time_s']:.6f}s; {p['reason']}. Frames are sampled, not necessarily consecutive.",crop=[x1,y1,x2,y2]))
            index+=1
    finally: cap.release()
    if wanted: raise ValueError('Missing exact temporal source frames: '+str(sorted(wanted)))
    context={k:v for k,v in analysis.items() if k!='selected'}
    context['sample_measurements']=[{k:v for k,v in p.items() if k!='index'} for p in analysis['selected']]
    context['assumptions']={k:assumptions.get(k,'unknown') for k in ('runners','posture')}
    result['measurements']['motion_sequence_context']=context
    result.setdefault('metadata',{}).update(motion_sequence_version=VERSION,additional_images=len(analysis['selected']),adapter_retrained_for_sequence=False)
    (job/'motion_sequence.json').write_text(json.dumps(analysis,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    return result
