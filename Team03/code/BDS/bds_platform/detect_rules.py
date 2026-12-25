"""공·글러브·투수판 검출 요약 + B01·B07 조항 후보 근거 (측정값 규칙, 모델이 아님).

입력: 관측 행(rows: 프레임별 ball/glove/rubber 검출, foot_rubber), 측정 특징(features: ball_separation_candidate, foot_contact),
      단계 분석(phase: 손 모음 구간, 투구 동작 시작)
- 공 놓음 후보: 선배 measurements.py 규칙 그대로 (빠르게 움직이는 손목 0.12 안의 공이 0.3초 안에 손목에서 0.15~0.8 떨어짐)
- 투수판: 발뒤꿈치~엄지발가락 선과 투수판 상자의 화면상 거리 (몸 높이 비율). 2D 투영이라 실제 접촉을 보증하지 않음
"""

RULES = dict(release_window_s=2.0,       # 투구 동작 시작 뒤 공 놓음을 찾는 시간
             rubber_min_ratio=0.5,       # B07 판단에 필요한 투수판 검출 비율 (손 모음~투구 시작 구간)
             contact_margin=0.01, separate_margin=0.04, off_min_frames=3)


def _runs(flags):
    out, s = [], None
    for i, f in enumerate(list(flags) + [False]):
        if f and s is None: s = i
        if not f and s is not None: out.append((s, i - 1)); s = None
    return out


def focus(phase):
    eps = phase['episodes']
    for cond in (lambda e: e['readiness']['first_ready'] is not None and e['posture']['main_action_start'] is not None,
                 lambda e: e['posture']['main_action_start'] is not None, lambda e: True):
        for e in eps:
            if cond(e): return e
    return None


def summarize(rows, feats, phase, rules=None, b07_config=None, b01_config=None):
    R = {**RULES, **(rules or {})}
    n = len(rows); fr = [r['source_frame_index_zero_based'] for r in rows]
    ts = [r.get('timestamp_s') for r in rows]
    fps = (n - 1) / (ts[-1] - ts[0]) if n > 1 and ts[0] is not None and ts[-1] and ts[-1] > ts[0] else None
    pit = [bool(r.get('pitcher')) for r in rows]; npit = max(1, sum(pit))
    ball = [bool(r.get('ball_detections')) for r in rows]
    glove = [bool(r.get('glove_detections')) for r in rows]
    rubber = [bool((r.get('foot_rubber') or {}).get('quality_ok')) for r in rows]
    out = dict(pitcher_frames=sum(pit), frames=n,
               ball_ratio=sum(b and p for b, p in zip(ball, pit)) / npit,
               glove_ratio=sum(g and p for g, p in zip(glove, pit)) / npit,
               rubber_ratio=sum(k and p for k, p in zip(rubber, pit)) / npit,
               release=None, release_status=None, rubber=None)
    # Always run before the legacy hand-episode early return.
    import b07_rules
    import b01_rules
    out['b07'] = b07_rules.evaluate(rows, feats, b07_config)
    out['b01'] = b01_rules.evaluate(rows, feats, out['b07'], b01_config)
    import no_ball_b01
    out['b01'] = no_ball_b01.apply(rows, phase, out['b07'], out['b01'], b01_config)
    rel_idx = [i for i, f in enumerate(feats) if f.get('ball_separation_candidate')]
    out['release_frames_all'] = [fr[i] for i in rel_idx]
    e = focus(phase)
    if e is None:
        out['release_status'] = '손 모음 구간이 없어 확인 안 함'; out['rubber'] = dict(status='손 모음 구간이 없어 확인 안 함')
        return out
    join, main = e['join'], e['posture']['main_action_start']
    # B01: 투구 동작 시작 뒤 공 놓음
    if main is None:
        out['release_status'] = '투구 동작 시작이 측정되지 않아 확인 안 함'
    elif fps is None:
        out['release_status'] = '시간 정보가 없어 확인 안 함 (공 놓음 후보는 초 단위 영상에서만 계산)'
    else:
        end = main + int(R['release_window_s'] * fps)
        hit = [i for i in rel_idx if main <= i <= end]
        if hit:
            out['release'] = fr[hit[0]]; out['release_status'] = 'found'
        elif end > n - 1:
            out['release_status'] = 'clip_ended'
        else:
            out['release_status'] = 'not_found'
    out['main_action_frame'] = fr[main] if main is not None else None
    # Legacy hand-window object summary only; final B07 uses out['b07'] independently.
    stop = (main if main is not None else e['close_end'])
    win = range(join, stop + 1)
    ok = [i for i in win if rubber[i]]
    ratio = len(ok) / max(1, len(win))
    gaps = {}
    for i in ok:
        fc = feats[i].get('foot_contact') or {}
        l, r = fc.get('left_gap_body_heights'), fc.get('right_gap_body_heights')
        if l is not None and r is not None: gaps[i] = (l, r)
    contact = [i for i, (l, r) in gaps.items() if min(l, r) <= R['contact_margin']]
    off_flags = [i in gaps and min(gaps[i]) >= R['separate_margin'] for i in win]
    off_runs = [(win[a], win[b]) for a, b in _runs(off_flags) if b - a + 1 >= R['off_min_frames']]
    rub = dict(window=(fr[join], fr[stop]), detected_ratio=ratio, measured_frames=len(gaps), contact_frames=len(contact),
               off_runs=[(fr[a], fr[b]) for a, b in off_runs])
    rub['status'] = ('검출 부족' if ratio < R['rubber_min_ratio'] or not gaps else
                     ('두 발 모두 떨어짐' if off_runs else ('접촉 관측' if contact else '판단 불가')))
    out['rubber'] = rub
    return out
