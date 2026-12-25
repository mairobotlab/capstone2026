"""Neutral clause-only B01 query. Its score never raises the overall verdict."""
import copy
import json
import b07_rules as B

VERSION = 'qwen_b01_interruption_evidence_v2'
POLICY = '''B01 조항 분류 지침:
공 미검출, 손 밖 공 분리 후보 없음, 공 궤적 없음은 던짐 여부 미확인입니다. 이것만으로 B01=true를 선택하지 마세요.
투구 관련 동작을 시작한 뒤 그 동작을 중단하거나 준비 자세로 되돌아가는 흐름 등, 중단을 뒷받침하는 관측 근거를 이미지와 측정값에서 확인하세요. 투구판 접촉 및 주자 조건도 함께 해석하세요.
공이 보이지 않아도 팔의 던짐 동작, 내딛기, 후속 동작이 이어지면 정상 투구 완료를 뒷받침할 수 있습니다. 다리를 든 자세의 일시적 저동작이나 정상적인 투구 후 멈춤만으로 중단을 단정하지 마세요.
motion_candidates는 제한된 관절 규칙이 찾은 시작·복귀 후보 시점일 뿐입니다. 후보 존재는 B01 정답이 아니며, 후보 부재도 중단이 없었다는 증명이 아닙니다. 가림·클립 종료·누락은 중단으로 바꾸지 마세요.
이 질의의 true는 B01을 뒷받침하는 충분한 근거가 있다는 뜻입니다. false는 그런 근거가 충분하지 않다는 뜻이며 전체 보크 여부를 다시 정하는 답이 아닙니다. B07/B13만 의심되면 false, 주자가 없으면 false입니다.'''


def augment(packet, det, assumptions):
    result = copy.deepcopy(packet)
    observed = det.get('b01') or {}
    # No detector verdict, zero-ball policy result, or class label is input.
    candidates = []
    for event in observed.get('events', [])[:8]:
        candidates.append({k: copy.deepcopy(event.get(k)) for k in
                           ('onset', 'confirmed', 'return_start', 'return_end', 'support_side')})
    result['measurements']['qwen_b01_context'] = dict(
        schema=VERSION, motion_candidates=candidates,
        motion_candidate_parameters={k: (observed.get('config') or {}).get(k) for k in
            ('return_tolerance', 'arm_still_limit', 'support_drift', 'return_seconds')},
        assumptions={k: assumptions.get(k, 'unknown') for k in ('runners', 'posture')},
        detection_absence_does_not_prove_no_throw=True)
    result.setdefault('metadata', {}).update(b01_decision='qwen', b01_prompt_version=VERSION,
                                            adapter_retrained_for_b01_prompt=False)
    return result


def base_packet(packet):
    """Keep the overall query at its pre-v9 input, without clause-query context."""
    result = copy.deepcopy(packet)
    result['measurements'].pop('qwen_b01_context', None)
    return result


def prompt_suffix(packet, b01_only=False):
    if not b01_only:
        return ''
    context = packet['measurements'].get('qwen_b01_context')
    if context is None:
        raise ValueError('Qwen B01 observation context missing')
    return ('\n\n' + POLICY + '\n[추가 관측]\n' +
            json.dumps(context, ensure_ascii=False, allow_nan=False) +
            '\n이번 추가 질의는 B01(6.02(a)(1)) 해당 여부만 묻습니다. '
            '답 JSON의 balk 값으로 B01의 충분한 근거가 있으면 true, 아니면 false를 선택하세요.')


def tier(p, thresholds):
    if not B.number(p) or not 0 <= p <= 1:
        raise ValueError('Invalid Qwen probability')
    return 'balk' if p >= thresholds['balk'] else 'suspect' if p >= thresholds['suspect'] else 'normal'


def should_query(p_all, thresholds, runners):
    return runners == 'yes' and tier(p_all, thresholds) != 'normal'


def combine(p_all, p_b01, thresholds, runners, b07):
    # Only the main score and independent B07 rule determine the final tier.
    decision = B.combine(p_all, thresholds, runners, b07, None)
    binary = tier(p_all, thresholds)
    b01 = tier(p_b01, thresholds) if p_b01 is not None else None
    eligible = should_query(p_all, thresholds, runners)
    skip = None if eligible else 'no_runners' if runners == 'no' else 'runners_unknown' if runners != 'yes' else 'overall_normal'
    decision.update(qwen_binary_tier=binary, qwen_tier=binary,
        b01_decision_source='qwen', b01_score_role='clause_only',
        p_b01=p_b01, qwen_b01_tier=b01, b01_query_skipped=skip,
        qwen_b01_applied=eligible and b01 == 'balk',
        rule_b01_applied=False, b01_no_ball_policy_applied=False)
    return decision
