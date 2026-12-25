"""Bounded, label-free object measurements consumed BEFORE Qwen inference.

Frame numbers are clip source frame IDs, never positions in the sparse image list.
No clause verdict, model score or detector-written explanation enters this payload.
"""
import copy
import math
from collections import Counter

VERSION = 'objects_before_qwen_v3_white_platform'
MAX_EPISODES = 4
MAX_RELEASES = 8
MAX_RUNS = 4
MAX_SAMPLES = 6

GUIDANCE = '''추가 객체 관측 해석 지침:
object_observations는 전체 프레임에서 요약한 공·글러브·투수판 측정값입니다. 기존 이미지와 자세·동작 측정값과 함께 최종 보크 여부를 판단하세요.
B01은 투구 관련 동작을 시작하고 중지했는지를 판단합니다. main_action은 관절 기반 동작 시작 후보이며 실제 투구 시작을 확정하지 않습니다. release_candidates는 손목 근처 공의 이후 분리 후보이며 송구·투구 완료나 공 낙하를 확정하지 않습니다. 공이 검출되지 않거나 분리 후보가 없다는 이유만으로 안 던졌다고 판단하지 마세요. 공 관측 비율, 연속 관측 여부, 동작 중단과 후속 영상을 함께 보세요.
B07은 투수판을 밟지 않은 상태에서 투구 관련 동작을 했는지를 판단합니다. rubber_window의 양발 거리, 지속 구간, main_action 당시 거리, 판 검출 신뢰도와 관절을 함께 보세요. 단순히 발이 떨어진 순간이나 정상적인 발 빼기·후속 동작만으로 B07로 판단하지 마세요. 화면상 거리이며 실제 접촉을 보증하지 않습니다. 중심발은 확인되지 않았다면 unknown입니다.
rubber_source가 white_platform_assumed이면 직접 촬영 영상에서 사용자가 흰 발판을 투수판으로 사용한다고 정한 조건입니다. 해당 후보를 기준으로 발 거리를 해석하되, 흰색만으로 공식 투수판임을 검증한 것은 아닙니다. geometry_score는 형태 점수이며 학습된 검출 확률이 아닙니다.
null은 미관측입니다. quality_status가 insufficient인 구간, 누락·장면 전환·추적 끊김을 연속된 정상 관측으로 해석하지 마세요. 모든 시간은 영상 인코딩 시간이고 실제 재생 속도는 미확인입니다. 검출 임계값은 실험용이며 야구 규칙의 시간·거리 기준이 아닙니다.
'''


def _number(value):
    return (round(float(value), 5) if isinstance(value, (int, float))
            and not isinstance(value, bool) and math.isfinite(value) else None)


def _ratio(count, total):
    return round(count / total, 5) if total else None


def _span(values):
    nums = [v for v in (_number(x) for x in values) if v is not None]
    return {'min': min(nums), 'max': max(nums)} if nums else None


def _stamp(rows, i):
    return {'frame': rows[i]['source_frame_index_zero_based'],
            'time_s': _number(rows[i].get('timestamp_s'))}


def _connected(a, b, max_gap):
    pa, pb = a.get('pitcher') or {}, b.get('pitcher') or {}
    if not pa or not pb or pa.get('track_id') is None or pa.get('track_id') != pb.get('track_id'):
        return False
    if (a.get('scene_id') != b.get('scene_id') or b.get('scene_change_suspected')
            or b['source_frame_index_zero_based'] != a['source_frame_index_zero_based'] + 1):
        return False
    ta, tb = _number(a.get('timestamp_s')), _number(b.get('timestamp_s'))
    return (ta is None and tb is None) or (ta is not None and tb is not None and 0 < tb-ta <= max_gap)


def _release_records(rows, feats, indices):
    result = []
    for i in indices:
        for c in feats[i].get('ball_separation_candidate') or []:
            result.append({**_stamp(rows, i), 'wrist_side': c.get('side', 'unknown'),
                           'later_frame': c.get('later_frame'),
                           'method': c.get('method', 'legacy_untracked_wrist_ball_proximity'),
                           'throw_or_drop_confirmed': False})
    return result


def _coverage(rows, indices):
    selected = [rows[i] for i in indices if rows[i].get('pitcher')]
    result = {'total_frames': len(indices), 'pitcher_observed_frames': len(selected),
              'ratio_denominator': 'pitcher_observed_frames'}
    for name in ('ball', 'glove', 'rubber'):
        boxes = [r.get(name + '_detections') or [] for r in selected]
        count = sum(bool(ds) for ds in boxes)
        result[name] = {'detected_frames': count, 'ratio': _ratio(count, len(selected)),
                        'confidence': _span(d.get('confidence') for ds in boxes for d in ds if d.get('detection_source') != 'white_platform_assumed')}
        if name == 'rubber':
            result[name]['source_detection_counts'] = dict(Counter(d.get('detection_source','baseballcv') for ds in boxes for d in ds))
            result[name]['white_platform_frames'] = sum(any(d.get('detection_source') == 'white_platform_assumed' for d in ds) for ds in boxes)
            result[name]['white_geometry_score'] = _span(d.get('geometry_score') for ds in boxes for d in ds if d.get('detection_source') == 'white_platform_assumed')
    result['rubber_quality_frames'] = sum(bool((r.get('foot_rubber') or {}).get('quality_ok')) for r in selected)
    return result


def _foot_sample(rows, feats, i):
    ft = rows[i].get('foot_rubber') or {}
    fc = feats[i].get('foot_contact') or {}
    quality = bool(rows[i].get('pitcher') and ft.get('quality_ok'))
    rubber = ft.get('rubber_candidate') or {}
    source = rubber.get('detection_source', 'baseballcv' if rubber else 'unknown')
    return {**_stamp(rows, i), 'rubber_quality_ok': quality,
            'rubber_confidence': _number(rubber.get('confidence')) if source != 'white_platform_assumed' else None,
            'rubber_source': source,
            'white_platform_assumed': source == 'white_platform_assumed',
            'rubber_geometry_score': _number(rubber.get('geometry_score')),
            'left_gap_body_heights': _number(fc.get('left_gap_body_heights')) if quality else None,
            'right_gap_body_heights': _number(fc.get('right_gap_body_heights')) if quality else None,
            'pivot_side': fc.get('pivot_side') or 'unknown'}


def _rubber_window(rows, feats, start, end, rules, max_gap):
    samples = [_foot_sample(rows, feats, i) for i in range(start, end + 1)]
    pairs = [s for s in samples if s['left_gap_body_heights'] is not None and s['right_gap_body_heights'] is not None]
    valid = sum(s['rubber_quality_ok'] for s in samples)
    runs, active = [], []
    def finish():
        if len(active) >= rules['off_min_frames']:
            a, b = active[0], active[-1]
            ta, tb = _number(rows[a].get('timestamp_s')), _number(rows[b].get('timestamp_s'))
            runs.append({'start': _stamp(rows, a), 'end': _stamp(rows, b), 'frames': len(active),
                         'duration_encoded_s': _number(tb-ta) if ta is not None and tb is not None else None})
    for i, s in zip(range(start, end + 1), samples):
        if active and not _connected(rows[active[-1]], rows[i], max_gap):
            finish(); active = []
        gaps = (s['left_gap_body_heights'], s['right_gap_body_heights'])
        if all(g is not None and g >= rules['separate_margin'] for g in gaps):
            active.append(i)
        else:
            finish(); active = []
    finish()
    # Samples give numeric context at the beginning/end and inside the window.
    positions = sorted({round(k * (len(samples)-1) / (MAX_SAMPLES-1)) for k in range(MAX_SAMPLES)})
    return {'start': _stamp(rows, start), 'end': _stamp(rows, end), 'frames': len(samples),
            'rubber_source_frames': dict(Counter(s['rubber_source'] for s in samples)),
            'rubber_quality_frames': valid, 'rubber_quality_ratio': _ratio(valid, len(samples)),
            'both_feet_measured_frames': len(pairs), 'unknown_pair_frames': len(samples)-len(pairs),
            'quality_status': 'usable' if pairs and valid / len(samples) >= rules['rubber_min_ratio'] else 'insufficient',
            'left_gap_body_heights': _span(s['left_gap_body_heights'] for s in samples),
            'right_gap_body_heights': _span(s['right_gap_body_heights'] for s in samples),
            'rubber_confidence': _span(s['rubber_confidence'] for s in samples if s['rubber_quality_ok']),
            'any_foot_gap_le_contact_margin_frames': sum(min(s['left_gap_body_heights'], s['right_gap_body_heights']) <= rules['contact_margin'] for s in pairs),
            'both_feet_gap_ge_separate_margin_runs': runs[:MAX_RUNS],
            'run_count_total': len(runs), 'runs_omitted': max(0, len(runs)-MAX_RUNS),
            'samples': [samples[i] for i in positions]}


def build(rows, measured, phase, rules=None):
    feats = measured['features']
    if len(rows) != len(feats) or any(r['source_frame_index_zero_based'] != f['frame'] for r, f in zip(rows, feats)):
        raise ValueError('Object observations and measurements have different frame IDs')
    if any(rows[i]['source_frame_index_zero_based'] <= rows[i-1]['source_frame_index_zero_based'] for i in range(1, len(rows))):
        raise ValueError('Object observation frame IDs must increase')
    R = {'release_window_s': 2.0, 'rubber_min_ratio': .5, 'contact_margin': .01,
         'separate_margin': .04, 'off_min_frames': 3, **(rules or {})}
    if not (0 < R['release_window_s'] and 0 <= R['contact_margin'] < R['separate_margin']
            and 0 <= R['rubber_min_ratio'] <= 1 and isinstance(R['off_min_frames'], int) and R['off_min_frames'] >= 1):
        raise ValueError('Invalid object measurement thresholds')
    max_gap = measured.get('config', {}).get('max_gap_seconds', .15)
    all_releases = _release_records(rows, feats, range(len(rows)))
    episodes = phase.get('episodes') or []
    result = {'schema': VERSION, 'time_unit': measured['time_unit'],
              'frame_reference': 'zero_based_source_frames_in_analysed_clip',
              'distance_unit': 'fraction_of_pitcher_bbox_height',
              'coverage': _coverage(rows, range(len(rows))),
              'release_candidates': all_releases[:MAX_RELEASES], 'release_candidate_count': len(all_releases),
              'release_candidates_omitted': max(0, len(all_releases)-MAX_RELEASES),
              'measurement_thresholds': R, 'episodes': [], 'episode_count_total': len(episodes),
              'episodes_omitted': max(0, len(episodes)-MAX_EPISODES),
              'physical_contact_verified': False, 'original_motion_speed_verified': False,
              'ball_identity_and_possession_verified': False,
              'interpretation': 'Missing detection is not absence. Full-frame boxes may belong to other players. All release/contact values are visual candidates, not rule verdicts.'}
    for e in episodes[:MAX_EPISODES]:
        start, main = e['join'], e['posture'].get('main_action_start')
        end = main if main is not None else e['close_end']
        if not (0 <= start <= end < len(rows)):
            raise ValueError('Invalid hand-join / main-action measurement window')
        episode = {'hand_join': _stamp(rows, start),
                   'main_action': _stamp(rows, main) if main is not None else None,
                   'rubber_window': _rubber_window(rows, feats, start, end, R, max_gap),
                   'main_action_feet': _foot_sample(rows, feats, main) if main is not None else None,
                   'release_window': {'status': 'no_main_action_candidate'}}
        if main is not None:
            t0 = _number(rows[main].get('timestamp_s'))
            if measured['time_unit'] != 'encoded_second' or t0 is None:
                episode['release_window'] = {'status': 'timing_unavailable'}
            else:
                indices = [main]
                for i in range(main+1, len(rows)):
                    ti = _number(rows[i].get('timestamp_s'))
                    if ti is None or ti < t0 or ti > t0 + R['release_window_s'] + 1e-6:
                        break
                    indices.append(i)
                candidates = _release_records(rows, feats, indices)
                last = indices[-1]
                next_t = _number(rows[last+1].get('timestamp_s')) if last+1 < len(rows) else None
                end_t = _number(rows[last].get('timestamp_s'))
                through_window = bool(end_t is not None and end_t >= t0+R['release_window_s']-1e-6)
                if not through_window and next_t is not None and next_t > t0+R['release_window_s']:
                    through_window = _connected(rows[last], rows[last+1], max_gap)
                continuous = all(_connected(rows[a], rows[b], max_gap) for a, b in zip(indices, indices[1:]))
                complete = bool(through_window and continuous and rows[main].get('pitcher'))
                status = 'candidate_observed' if candidates else ('not_observed_in_complete_window' if complete else 'window_incomplete')
                episode['release_window'] = {'start': _stamp(rows, main), 'requested_seconds': R['release_window_s'],
                     'last_observed': _stamp(rows, last), 'continuous_pitcher_window': complete, 'status': status,
                     'coverage': _coverage(rows, indices), 'candidates': candidates[:MAX_RELEASES],
                     'candidate_count': len(candidates), 'candidates_omitted': max(0, len(candidates)-MAX_RELEASES)}
        result['episodes'].append(episode)
    return result


def augment(packet, rows, measured, phase, rules=None):
    result = copy.deepcopy(packet)
    result['measurements']['object_observations'] = build(rows, measured, phase, rules)
    result.setdefault('metadata', {}).update(qwen_object_context=VERSION,
                                           object_input_adapter_retrained=False,
                                           original_thresholds_revalidated=False)
    return result
