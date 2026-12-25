"""Joint B01/B13 review of chronological evidence; no score-max override."""
import b07_rules as B
import qwen_b01
from temporal_evidence import VERSION

GUIDANCE = '''추가 시간순 동작 검토:
motion_sequence 이미지는 기존 주요 장면과 별도로 제공하는 투수 전신 사진입니다. window_id별로 시간순으로 보세요. 서로 다른 window 사이의 동작을 연결하지 마세요. 사진 간격은 일정하지 않을 수 있으며 실제 시각과 원본 프레임 번호를 확인하세요.
손 모음 → 첫 움직임 → 재정지 후보 → 이후 움직임과 투구 후속 동작을 함께 검토하세요. 첫 움직임을 최종 투구 시작으로 미리 단정하지 마세요. 뒤의 정지 하나가 앞서 발생한 동작 중단을 없애지는 않습니다.
B13: 주자가 있는 세트 포지션에서 홈으로 투구하기 전에 완전히 정지했는지 검토하세요. 몸통·팔이 작게 움직여도 다리가 계속 움직였다면 전신 정지 근거가 아닙니다. 그러나 손 모음 뒤 어떤 움직임이 한 번 있었다는 것만으로 B13은 아닙니다. 0.2초는 실험용 저동작 후보 기준이고 공식 규칙의 최소 시간이 아닙니다.
B01: 투구판에 접촉한 상태에서 투구 관련 동작을 시작했다가 중단·복귀하고 다시 시작하는 흐름을 검토하세요. 투구 전 정지 후보가 있어도 별도로 검사하세요. 작은 동작 모두가 투구 개시는 아니며, 다리 들기의 일시적인 저속 구간이나 정상 투구 후 멈춤만으로 중단을 단정하지 마세요.
low_motion_runs는 전체 관절 프레임의 세 부위가 동시에 기준 이하인 구간입니다. 확정된 합법적 정지는 아닙니다. motion_runs, phase_action_candidates, wrist_peak_candidate도 관측 후보이며 정답이 아닙니다. 손 모음 진입이 잘린 영상(left_censored), 관절 누락, 생략된 구간, 큰 사진 간격에서는 정지 부재나 중단을 단정하지 마세요. 사진이 드문 구간의 시간 판단은 전체 프레임 측정값과 관측 품질을 함께 보세요.
공 미검출이나 공 분리 후보 없음은 미투구의 증거가 아닙니다. 정상 투구의 내딛기·팔 움직임·후속 동작도 함께 보세요. 뒤에 공을 던졌더라도 그 전에 이미 중단한 동작이 있었는지는 별개로 검토하세요.
주자·자세의 사용자 설정은 가정입니다. 와인드업이면 B13 정지 조건을 적용하지 마세요. 정보 부족만으로 보크=true를 선택하지 마세요. B07은 시스템의 독립 규칙에서 검사합니다.'''


def prompt_suffix(query):
    if query == 'balk':
        task = '전체 질의: B01과 B13을 모두 검토하여 둘 중 하나라도 충분한 근거가 있을 때 balk=true, 아니면 false를 선택하세요. B07만을 이유로 이 값에 true를 선택하지 마세요.'
    elif query in ('b01', 'b13'):
        task = f'조항 질의: {query.upper()}의 충분한 근거가 있는지만 JSON의 balk=true/false로 답하세요. 다른 조항만 해당하거나 근거가 부족하면 false입니다. 이 답은 전체 판정의 등급을 바꾸지 않습니다.'
    else:
        raise ValueError('Unknown motion query: '+query)
    return '\n\n'+GUIDANCE+'\n'+task


def combine(p_all, scores, thresholds, runners, b07):
    decision = B.combine(p_all, thresholds, runners, b07, None)
    eligible = qwen_b01.should_query(p_all, thresholds, runners)
    supported = [name for name in ('B01','B13') if eligible and scores.get(name) is not None and qwen_b01.tier(scores[name],thresholds)=='balk']
    decision.update(qwen_binary_tier=qwen_b01.tier(p_all,thresholds),
        motion_decision_source='qwen_joint', motion_version=VERSION,
        clause_scores=scores, qwen_supported_clauses=supported, clause_score_role='classification_only',
        rule_b01_applied=False, b01_no_ball_policy_applied=False)
    return decision


def explain_result(out, packet, decision):
    context=packet['measurements'].get('motion_sequence_context',{})
    out['clauses']=[c for c in out['clauses'] if c['id'] not in ('6.02(a)(1)','6.02(a)(13)')]
    names={'B01':('6.02(a)(1)','투구 관련 동작 시작 후 중단'),
           'B13':('6.02(a)(13)','세트 포지션에서 완전 정지 없이 투구')}
    for clause in decision['qwen_supported_clauses']:
        cid,name=names[clause]
        out['clauses'].append(dict(id=cid,name=name,source='qwen_motion_clause_score',
            basis=f"시간순 추가 프레임과 관절 측정값을 함께 검토한 {clause} 분류 점수 {decision['clause_scores'][clause]:.3f}. 모델이 특정 근거 프레임을 확정한 결과는 아님."))
    out['facts'].append(f"손 모음 이후 동작 사진 {packet['metadata']['additional_images']}장 추가 · 관측 구간 {len(context.get('windows',[]))}개 · 기존 관절 좌표로 측정")
    for key,score in decision['clause_scores'].items():
        out['detections'].append(f'{key} 추가 분류: '+(f'{score:.3f}' if score is not None else '미실행 (전체 정상 또는 주자 조건 미확인)'))
    out['notes'].append('첫 정지 존재와 정지 뒤 투구 관련 동작의 중단을 별도로 검토. 조항별 추가 점수로 전체 판정을 올리지 않음')
    out['notes'].append('추가 프레임 입력은 기존 C3 어댑터에 재학습 없이 적용한 실험. 실제 정확도 및 점수 기준 재검증 필요')
    if any(w.get('left_censored') for w in context.get('windows',[])):
        out['notes'].append('일부 구간은 손 모음 진입 전 영상이 확인되지 않음. 앞서 정지했을 가능성을 배제할 수 없음')
    if context.get('omitted_windows'):
        out['notes'].append(f"입력 예산으로 {context['omitted_windows']}개 추가 관측 구간이 생략됨")
    out['consistency']='Qwen 시간순 조항 후보' if decision['qwen_supported_clauses'] else 'B07 규칙 충족' if decision.get('rule_b07_applied') else '조항 미확인' if decision['tier']!='normal' else '전체 모델 정상'
    return out
