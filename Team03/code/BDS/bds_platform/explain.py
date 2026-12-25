"""측정값으로 쓰는 설명·조항 후보 (모델이 쓰지 않음). 숫자는 모두 입력 묶음(packet)의 측정값에서 가져온다."""

NAME = {'6.02(a)(1)': '투구 관련 동작을 시작한 뒤 투구를 완료하지 않음',
        '6.02(a)(7)': '투수판에 발을 대지 않고 투구 관련 동작을 함',
        '6.02(a)(13)': '세트 포지션에서 완전히 정지하지 않고 투구함'}


def focus_episode(eps):
    for cond in (lambda e: e.get('set_ready_frame') is not None and e.get('main_action_candidate_frame') is not None,
                 lambda e: e.get('main_action_candidate_frame') is not None,
                 lambda e: True):
        for e in eps:
            if cond(e): return e
    return None


def build(packet, times, tier, assumptions, det=None, decision=None):
    """packet: C 입력 묶음, times: {frame: 인코딩 초}, tier: balk|suspect|normal|withheld,
    assumptions: dict(runners='yes'|'no', posture='unknown'|'set'|'windup').
    반환: dict(facts=[...], clauses=[...], consistency=..., notes=[...], markers=[...])"""
    m = packet['measurements']; eps = (m.get('phase_context') or {}).get('episodes') or []
    sec = m.get('time_unit') == 'encoded_second'

    def at(f):
        if f is None: return '미검출'
        t = times.get(f)
        return f'{t:.2f}초 (f{f})' if (sec and t is not None) else f'f{f}'

    def dur(r):
        return f"{r['duration_encoded_s']:.2f}초" if r.get('duration_encoded_s') is not None else f"{r['frames']}프레임"

    out = dict(facts=[], clauses=[], consistency=None, notes=[], markers=[], detections=[])
    rubber_summary = ((m.get('object_observations') or {}).get('coverage') or {}).get('rubber') or {}
    white_frames = rubber_summary.get('white_platform_frames', 0)
    if white_frames:
        out['detections'].append(f'직접 촬영의 흰 발판을 투수판으로 사용: {white_frames}프레임')
        out['notes'].append('흰 발판을 투수판으로 사용하는 촬영 조건. 발과 판의 화면상 거리를 측정하며 실제 접촉을 확정하지 않음')
    hands = m.get('hand_join_evidence') or {}
    ball_sequence = m.get('ball_sequence') or {}
    if ball_sequence:
        out['detections'].append(f"손 근처 공 후보: {ball_sequence.get('near_hand_frames', 0)}프레임 · 손 주변 확대 검출에서 추가/선택된 공: {ball_sequence.get('roi_ball_frames', 0)}프레임")
        out['notes'].append('공이 뒤에 분리되어도 앞선 투구 동작 중단 여부는 별도 확인해야 함')
    if hands:
        close_count = hands.get('glove_close_frames', 0)
        if close_count:
            out['facts'].append(f'글러브와 반대 손목의 근접 관측으로 손 모음 후보 보완: {close_count}프레임')
        if (hands.get('state_counts') or {}).get('HOLD', 0):
            out['notes'].append('짧은 손 가림은 구간 연결에만 사용하며 정지 근거로 세지 않음')
        out['notes'].append('손 모음과 정지는 별도 측정. 관절이 가려진 구간은 움직임 0으로 대체하지 않음')
    det = det or {}; decision = decision or {}
    b07 = det.get('b07') or {}
    b01_result = det.get('b01') or {}
    qwen_joint_mode = decision.get('motion_decision_source') == 'qwen_joint'
    qwen_b01_mode = decision.get('b01_decision_source') == 'qwen' or qwen_joint_mode
    clause_tier = decision.get('qwen_binary_tier', decision.get('qwen_tier', tier))
    if assumptions.get('runners') == 'no': clause_tier = 'normal'
    if det:   # 공·글러브·투수판 검출 요약 (투수가 잡힌 프레임 기준)
        out['detections'].append(f"검출 비율: 공 {det['ball_ratio']*100:.0f}% · 글러브 {det['glove_ratio']*100:.0f}% · 투수판 {det['rubber_ratio']*100:.0f}% (투수가 잡힌 {det['pitcher_frames']}프레임 기준)")
        rs = det.get('release_status')
        if rs == 'found': out['detections'].append(f"손에서 공 분리 후보: {at(det['release'])} (투구·송구·낙구 구분 전)")
        elif rs == 'not_found': out['detections'].append(f"공 궤적 확인 불가: 동작 시작({at(det.get('main_action_frame'))}) 뒤 연속된 공 분리 관측 부족. B01 동작 중단 검사는 별도 수행")
        elif rs == 'clip_ended': out['detections'].append('공 놓음: 투구 동작 시작 뒤 2초가 되기 전에 영상이 끝나 확인 불가')
        elif rs: out['detections'].append('공 놓음: ' + rs)
        rb = {} if b07 else (det.get('rubber') or {})
        if rb.get('window'):
            w = rb['window']
            line = f"투수판 (손 모음 {at(w[0])} ~ 투구 시작 {at(w[1])}): 검출 {rb['detected_ratio']*100:.0f}%, "
            if rb['status'] == '두 발 모두 떨어짐':
                line += '두 발 모두 떨어진 구간 ' + ', '.join(f'{at(a)}~{at(b)}' for a, b in rb['off_runs'][:3])
            elif rb['status'] == '접촉 관측':
                line += f"발과 투수판 맞닿음 {rb['contact_frames']}프레임"
            else:
                line += rb['status']
            out['detections'].append(line)
        elif rb.get('status'):
            out['detections'].append('투수판: ' + rb['status'])
    e = focus_episode(eps)
    if e is None:
        out['facts'].append('손 모음 구간 확인 불가: 양손목 또는 글러브·반대 손목의 연속 관측을 확인해야 함')
        out['consistency'] = '측정 불가'
    else:
        join, ready, main = e.get('hand_join_frame'), e.get('set_ready_frame'), e.get('main_action_candidate_frame')
        knee, sep = e.get('knee_lift_candidate_frame'), e.get('hand_separation_candidate_frame')
        stops = e.get('post_join_pre_action_low_motion') or []
        longest = max(stops, key=lambda r: r.get('duration_encoded_s') or r.get('frames') or 0) if stops else None
        moves = [x.get('next_motion_frame') for x in (e.get('post_join_motion_candidates') or []) if x.get('next_motion_frame') is not None]
        out['facts'].append('손 모음 후보: ' + at(join) + (' (모으기 시작한 순간은 확인되지 않음)' if e.get('left_censored') else ''))
        if longest:
            a0, a1 = longest['start_frame'], longest['end_frame']
            span = (f"{times[a0]:.2f}~{times[a1]:.2f}초, f{a0}~f{a1}" if sec and times.get(a0) is not None and times.get(a1) is not None else f"f{a0}~f{a1}")
            out['facts'].append(f"투구 동작 전 정지: {dur(longest)} ({span})")
        else:
            out['facts'].append('투구 동작 전 정지: 측정되지 않음')
        start_kind = '다리 들기' if (knee is not None and (sep is None or knee <= sep)) else ('손 갈라짐' if sep is not None else None)
        out['facts'].append(f'투구 동작 시작: {at(main)}' + (f' ({start_kind})' if main is not None and start_kind else ''))
        if moves: out['facts'].append('정지 뒤 움직임: ' + ', '.join(at(x) for x in moves[:3]))
        for k, name in [(join, '손 모음'), (main, '투구 동작 시작')]:
            if k is not None: out['markers'].append(dict(kind=name, frame=k))
        if longest: out['markers'].append(dict(kind='정지', start_frame=longest['start_frame'], end_frame=longest['end_frame']))
        for x in moves[:3]: out['markers'].append(dict(kind='정지 뒤 움직임', frame=x))

        # 조항 후보: 보크/의심일 때만, 측정값 조건으로
        if clause_tier in ('balk', 'suspect'):
            if longest is None and main is not None and (ready is not None or join is not None):
                if assumptions.get('posture') == 'windup':
                    out['notes'].append('와인드업으로 가정했으므로 6.02(a)(13) 정지 조건은 적용하지 않음')
                else:
                    out['clauses'].append(dict(id='6.02(a)(13)', name=NAME['6.02(a)(13)'],
                                               basis='손 모음 뒤 투구 동작 시작 전까지 정지가 측정되지 않음'))
            b01 = []
            if not qwen_b01_mode and moves and main is None: b01.append('정지 뒤 움직임이 있었으나 투구 동작이 측정되지 않음')
            if det.get('release_status') == 'not_found':
                out['notes'].append('공 분리 후보가 없거나 공이 검출되지 않으면 던짐 여부 미확인. 이것만으로 B01을 판단하지 않음')
            if b01: out['clauses'].append(dict(id='6.02(a)(1)', name=NAME['6.02(a)(1)'], basis=' / '.join(b01)))
            if not out['clauses']:
                out['notes'].append('측정값으로는 조항을 특정하지 못함')
            out['consistency'] = '일치' if out['clauses'] else '측정 불가'
        else:
            if longest is None and main is not None and e.get('posture_candidate') == 'SET':
                out['consistency'] = '확인 필요'
                out['notes'].append('세트 자세 후보인데 정지가 측정되지 않음')
            else:
                out['consistency'] = '측정 불가' if longest is None else '일치'
    # B07 is outside the hand-episode and Qwen-tier branches.
    if b07:
        matches = [x for x in b07.get('events', []) if x['state'] == 'MATCH']
        applied = b07.get('state') == 'MATCH' and b07.get('rule_satisfied') and assumptions.get('runners') == 'yes'
        label = '조건 충족' if b07.get('state') == 'MATCH' else '미접촉 조건 미충족' if b07.get('state') == 'NO_MATCH' else '확인 불가'
        out['detections'].append('B07 독립 규칙 검사: ' + label + f" · 전체 {b07.get('frames_scanned', 0)}프레임 검사 · 손 모음 여부 사용 안 함")
        if applied:
            basis = []
            for hit in matches[:4]:
                samples = hit['foot_samples']; a, z = samples[0]['frame'], samples[-1]['frame']
                basis.append(f"투구 동작 시작 {at(hit['onset']['frame'])}, 양발 미접촉 관측 {at(a)}~{at(z)}")
                out['markers'].append(dict(kind='B07 근거', start_frame=a, end_frame=hit['confirmed']['frame']))
            out['clauses'].append(dict(id='6.02(a)(7)', name=NAME['6.02(a)(7)'], basis=' / '.join(basis), source='rule_b07'))
            out['facts'].append('주자 있음 가정에서 B07 규칙 조건을 충족하여 최종 보크 판정에 반영')
            out['consistency'] = 'B07 규칙 충족'
        elif matches and assumptions.get('runners') != 'yes':
            out['notes'].append('미접촉 투구 동작 조건은 관측했으나 주자 있음이 설정되지 않아 B07 자동 판정에 적용하지 않음')
        if not b07.get('motion_event_count'):
            out['facts'].append('B07: 지지발이 안정된 다리 들기 등 투구 시작 후보 미확인 (팔 동작·공 던짐은 필수 조건 아님)')
        elif b07.get('state') == 'UNKNOWN':
            out['facts'].append('B07: 동작 시작 당시 발·판 관측 부족 또는 거리 경계 구간으로 확인 불가')
        out['notes'].append('B07은 관절 기반 동작과 화면상 양발·판 거리의 연구용 규칙 판정. 실제 접촉 및 동작 분류 정확도는 추가 검증 필요')
    if b01_result and not qwen_b01_mode:
        hits = [x for x in b01_result.get('events', []) if x['state'] == 'MATCH']
        applied = bool(hits) and assumptions.get('runners') == 'yes'
        out['detections'].append('B01 중단·복귀 동작 검사: ' + ('조건 충족' if hits else '중단·복귀 확정 근거 부족'))
        if applied:
            basis = []
            for hit in hits[:4]:
                basis.append(f"판 접촉 상태의 다리 들기 시작 {at(hit['onset']['frame'])} → 팔의 던짐 동작 없이 준비 자세 복귀 {at(hit['return_start']['frame'])}~{at(hit['return_end']['frame'])}")
                out['markers'].append(dict(kind='B01 근거', start_frame=hit['onset']['frame'], end_frame=hit['return_end']['frame']))
            out['clauses'] = [c for c in out['clauses'] if c['id'] != '6.02(a)(1)']
            out['clauses'].append(dict(id='6.02(a)(1)', name=NAME['6.02(a)(1)'], basis=' / '.join(basis), source='rule_b01'))
            out['facts'].append('공 검출 여부와 별개로, 관절의 투구 시작→중단·복귀 흐름을 근거로 B01을 최종 판정에 반영')
            out['consistency'] = 'B01·B07 규칙 충족' if decision.get('rule_b07_applied') else 'B01 규칙 충족'
        elif any(x.get('pose_abort_observed') for x in b01_result.get('events', [])):
            out['facts'].append('동작 중단·복귀 후보는 있으나 판 접촉 또는 주자 조건이 확인되지 않아 동작 중단 규칙 단독으로는 B01을 확정하지 않음')
        out['notes'].append('B01 동작 중단 규칙은 판 접촉·지지발 유지·다리 들기 후 복귀·양팔 연속 관측을 확인함')
        policy = b01_result.get('no_ball_policy') or {}
        if policy.get('enabled'):
            matches = [x for x in policy.get('events', []) if x['state'] == 'MATCH']
            out['detections'].append('B01 공 미검출 정책: ' + ('조건 충족' if matches else '미충족 또는 후속 관측 부족'))
            if matches and assumptions.get('runners') == 'yes':
                bases = []
                for hit in matches[:4]:
                    bases.append(f"투구 시작 {at(hit['onset']['frame'])} 뒤 {hit['observed_window_s']:.2f}초, {hit['observed_frames']}프레임에서 공 검출 0회 → 사용자 지정 B01")
                    out['markers'].append(dict(kind='B01 공 미검출',start_frame=hit['onset']['frame'],end_frame=hit['end']['frame']))
                existing = next((c for c in out['clauses'] if c['id']=='6.02(a)(1)'), None)
                if existing:
                    existing['basis'] += ' / ' + ' / '.join(bases)
                    existing['no_ball_policy_applied'] = True
                else:
                    out['clauses'].append(dict(id='6.02(a)(1)',name=NAME['6.02(a)(1)'],basis=' / '.join(bases),source='user_no_ball_policy',no_ball_policy_applied=True))
                out['facts'].append('투구 시작 후 공 미검출을 B01로 처리하는 사용자 지정 규칙으로 최종 보크 판정')
                out['notes'] = [n for n in out['notes'] if n!='측정값으로는 조항을 특정하지 못함']
                out['consistency'] = '사용자 지정 공 미검출 B01 적용'
                out['notes'].append('실제로 안 던졌다는 확인은 아님. 검출기가 공을 놓친 정상 투구도 B01로 표시될 수 있음')
    if qwen_b01_mode and not qwen_joint_mode:
        score=decision['p_b01']
        if score is None:
            why = {'overall_normal':'전체 모델 판정 정상','no_runners':'주자 없음','runners_unknown':'주자 조건 미확인'}.get(decision.get('b01_query_skipped'),'질의 미실행')
            out['detections'].append('B01 추가 분류 생략: ' + why)
        else:
            out['detections'].append(f'Qwen B01 조항 분류 점수: {score:.3f} (전체 판정을 바꾸지 않음)')
        out['facts'].append('전체 보크 여부는 기본 Qwen 판정에 따르며 B07 독립 규칙은 별도로 반영. B01 추가 점수는 조항 분류에만 사용')
        if decision.get('qwen_b01_applied'):
            out['clauses'].append(dict(id='6.02(a)(1)',name=NAME['6.02(a)(1)'],source='qwen_b01_score',
                basis=f'전체 모델 판정이 보크/의심인 표본에서 B01 해당 여부를 추가 질의한 점수 {score:.3f}. 공 미검출만으로 선택하지 않도록 지시함. 이 문장은 시스템 설명이며 모델이 근거 장면을 검증했다는 뜻은 아님.'))
            out['consistency']='Qwen B01 조항 후보'
            out['notes']=[n for n in out['notes'] if n!='측정값으로는 조항을 특정하지 못함']
        out['notes'].append('추가 LoRA 학습 없이 프롬프트를 변경한 추론. 새 프롬프트의 정확도와 점수 경계는 아직 재검증하지 않음')
        out['notes'].append('공 미검출은 미투구의 증거가 아님. B01 추가 질문만으로 정상 판정을 보크로 올리지 않음')
    if e is not None and e.get('left_censored'):
        out['notes'].append('손 모음 진입 전후가 충분히 관측되지 않아 그 전의 정지는 확인할 수 없음')
    if assumptions.get('runners') == 'no':
        out['notes'].append('주자 없음으로 가정: 규칙상 보크가 성립하지 않아 정상으로 처리')
    elif assumptions.get('runners') == 'yes':
        out['notes'].append('주자가 있다고 가정함')
    if assumptions.get('posture') == 'set':
        out['notes'].append('세트 포지션으로 가정함')
    elif assumptions.get('posture') == 'windup' and not any('와인드업' in n for n in out['notes']):
        out['notes'].append('와인드업으로 가정함 (6.02(a)(13) 정지 조건 적용 안 함)')
    if sec:
        out['notes'].append('시간은 영상 인코딩 기준 (느린 화면이면 실제 시간과 다름)')
    return out
