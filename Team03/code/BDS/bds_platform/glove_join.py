"""Glove-assisted hand-join candidates. Never impute pose or zero motion.

Installed only in the packet-building child process. Shared lab source files,
raw observations, wrist distances and motion measurements remain unchanged.
"""
import copy
import hashlib
import math
from collections import Counter
from pathlib import Path

VERSION = 'glove_hand_join_v2_strict'
DEFAULTS = dict(glove_conf=.35, wrist_box_gap=.015, wrist_box_open=.025,
                wrist_box_glove_fraction=.15, wrist_close_gap=.045, wrist_open_gap=.065,
                association_gap=.08, side_margin=.025, side_confirm_frames=3,
                association_memory_s=.5, association_memory_frames=12,
                max_hold_seconds=.12, max_glove_shift=.06,
                min_glove_height=.02, max_glove_height=.25, max_glove_width=.30)
GUIDANCE = ('손 모음은 손목-손목 거리 또는 투수에 연결된 글러브와 반대 손목의 근접 관측으로 찾은 후보다. '
            'hand_gap은 원래 손목 간격이며 글러브 간격과 다르다. 글러브 검출만으로 손 모음이 성립하지 않는다. '
            'HOLD는 직전 근접 관측의 짧은 가림 추정이며 새 손 모음이나 정지 근거가 아니다. '
            '가려진 관절은 보간하거나 움직임 0으로 대체하지 않았다. 정지 미측정은 무정지의 증거가 아니다.')


def _box(value):
    try:
        b = [float(x) for x in value]
        return b if len(b) == 4 and all(math.isfinite(x) for x in b) and b[2] > b[0] and b[3] > b[1] else None
    except (TypeError, ValueError):
        return None


def _center(b):
    return [(b[0]+b[2])/2, (b[1]+b[3])/2]


def _distance(a, b):
    return math.hypot(a[0]-b[0], a[1]-b[1])


def _gap(p, b):
    return math.hypot(max(b[0]-p[0], 0, p[0]-b[2]), max(b[1]-p[1], 0, p[1]-b[3]))


def _near_box(a, b, h, cfg):
    if a is None or b is None:
        return False
    area_a = (a[2]-a[0])*(a[3]-a[1]); area_b = (b[2]-b[0])*(b[3]-b[1])
    ratio = area_a / max(area_b, 1e-9)
    return .4 <= ratio <= 2.5 and _distance(_center(a), _center(b))/h <= cfg['max_glove_shift']


def _points(row, conf):
    from measurements import points
    return {k: v for k, v in points(row, conf).items() if len(v) == 2 and all(math.isfinite(float(x)) for x in v)}


def enrich(rows, measured, config=None):
    """Add independent evidence. f.hand_gap and all speeds are untouched."""
    from measurements import connected
    cfg = {**DEFAULTS, **(config or {})}
    features = measured['features']; seconds = measured['time_unit'] == 'encoded_second'
    if len(rows) != len(features) or any(r['source_frame_index_zero_based'] != f['frame'] for r, f in zip(rows, features)):
        raise ValueError('Glove evidence requires aligned all-frame observations')
    locked_side = pending_side = None; pending_count = 0
    last_association = None; previous_box = None; last_close = None
    for i, (row, f) in enumerate(zip(rows, features)):
        if i == 0 or not connected(rows[i-1], row, seconds, measured['config']):
            locked_side = pending_side = None; pending_count = 0
            last_association = None; previous_box = None; last_close = None
        p = row.get('pitcher'); pb = _box((p or {}).get('bbox')); pts = _points(row, measured['config']['joint_conf'])
        h = pb[3]-pb[1] if pb else 1
        raw = f['hand_gap']
        cue = dict(state='UNKNOWN', method='unavailable', raw_wrist_gap=raw,
                   glove_bbox=None, glove_confidence=None, glove_side=None,
                   opposite_wrist_box_gap=None, body_points=None,
                   inferred=False, physical_hand_contact_verified=False)
        # Keep original hysteresis when object evidence is unavailable.
        if raw is not None:
            cue.update(state='CLOSE' if raw <= cfg['wrist_close_gap'] else 'OPEN' if raw >= cfg['wrist_open_gap'] else 'INTERMEDIATE', method='wrists')
        candidates = []
        for d in row.get('glove_detections') or []:
            b = _box(d.get('bbox')); conf = d.get('confidence')
            if b is None or not pb or not isinstance(conf, (int, float)) or not math.isfinite(conf) or conf < cfg['glove_conf']:
                continue
            c = _center(b)
            if not (pb[0]-.03*h <= c[0] <= pb[2]+.03*h and pb[1] <= c[1] <= pb[3]):
                continue
            if not (cfg['min_glove_height'] <= (b[3]-b[1])/h <= cfg['max_glove_height'] and (b[2]-b[0])/h <= cfg['max_glove_width']):
                continue
            gaps = {s: _gap(pts[s+'_wrist'], b)/h for s in ('left', 'right') if s+'_wrist' in pts}
            near = min(gaps.values(), default=math.inf)
            continuity = locked_side is not None and _near_box(b, previous_box, h, cfg)
            if near <= cfg['association_gap'] or continuity:
                candidates.append((near if math.isfinite(near) else .1, -conf, b, gaps, float(conf)))
        candidates.sort(key=lambda x: (x[0], x[1]))
        # Multiple nearby gloves are ambiguous; do not assign a catcher's glove.
        candidate = candidates[0] if candidates and (len(candidates) == 1 or candidates[1][0]-candidates[0][0] > .02) else None
        if candidate:
            _, _, box, gaps, confidence = candidate
            same = _near_box(box, previous_box, h, cfg)
            if previous_box is not None and not same:
                locked_side = pending_side = None; pending_count = 0; last_association = last_close = None
            if last_association is not None:
                elapsed = row['timestamp_s']-rows[last_association]['timestamp_s'] if seconds else i-last_association
                if elapsed > (cfg['association_memory_s'] if seconds else cfg['association_memory_frames']):
                    locked_side = None
            # Learn glove side only while the two wrists are clearly separated.
            centers = {s: _distance(pts[s+'_wrist'], _center(box))/h for s in gaps}
            side = min(centers, key=centers.get) if len(centers) == 2 else None
            other = 'right' if side == 'left' else 'left'
            unambiguous = (side is not None and centers[other]-centers[side] >= cfg['side_margin']
                           and gaps[side] <= cfg['association_gap'] and gaps[other] >= cfg['wrist_box_open'])
            if unambiguous:
                pending_count = pending_count+1 if pending_side == side else 1; pending_side = side
                if pending_count >= cfg['side_confirm_frames']:
                    locked_side = side; last_association = i
            else:
                pending_side = None; pending_count = 0
            # A continuously observed glove-side wrist supports the existing link.
            if locked_side in gaps and gaps[locked_side] <= cfg['association_gap']:
                last_association = i
            # When both wrists overlap the same box, side identity is unnecessary.
            # Use both body size and glove size. A large person box must not
            # turn a visibly detached hand into contact with an expanded glove.
            close_limit = min(cfg['wrist_box_gap'], cfg['wrist_box_glove_fraction'] * max(box[2]-box[0], box[3]-box[1])/h)
            paired = len(gaps) == 2 and max(gaps.values()) <= close_limit
            free = ('right' if locked_side == 'left' else 'left') if locked_side else None
            free_gap = gaps.get(free)
            linked = locked_side is not None and (locked_side in gaps and gaps[locked_side] <= cfg['association_gap'] or same)
            direct = paired or (linked and free_gap is not None and free_gap <= close_limit)
            # Visible free wrist + continuous glove can renew an established association;
            # it cannot establish a glove side for the first time.
            if direct and locked_side:
                last_association = i
            if paired and free is None:
                free = max(gaps, key=gaps.get); free_gap = gaps[free]
            cue.update(glove_bbox=box, glove_confidence=confidence, glove_side=locked_side,
                       opposite_wrist_box_gap=free_gap, glove_close_limit=close_limit)
            if direct:
                cue.update(state='CLOSE', method='glove_opposite_wrist', body_points=[_center(box), list(map(float, pts[free+'_wrist']))])
            # If raw wrists are close but one body's position is occluded, direct
            # glove evidence still provides a separately named body proxy.
            if direct:
                cue['glove_close_observed'] = True
                cue['glove_body_points'] = [_center(box), list(map(float, pts[free+'_wrist']))]
                last_close = i
            elif linked and free_gap is not None:
                # Explicit object evidence takes precedence over wrist-to-wrist
                # proximity; a visible gap must never fall back to CLOSE.
                cue.update(state='OPEN' if free_gap >= cfg['wrist_box_open'] else 'INTERMEDIATE', method='glove_opposite_wrist')
                last_close = None
            elif len(gaps) == 2 and max(gaps.values()) > close_limit:
                cue.update(state='OPEN' if max(gaps.values()) >= cfg['wrist_box_open'] else 'INTERMEDIATE', method='glove_visible_gap')
                last_close = None
            elif cue['state'] == 'UNKNOWN' and linked and free_gap is None and last_close is not None and seconds and same:
                if 0 < row['timestamp_s']-rows[last_close]['timestamp_s'] <= cfg['max_hold_seconds']:
                    cue.update(state='HOLD', method='brief_glove_occlusion', inferred=True)
            previous_box = box
        else:
            # A gap in object observations breaks association. No ghost glove.
            locked_side = pending_side = None; pending_count = 0
            last_association = previous_box = last_close = None
        f['hand_join'] = cue
    measured['hand_join_summary'] = dict(version=VERSION, config=cfg,
        glove_close_frames=sum(f['hand_join']['state'] == 'CLOSE' and f['hand_join']['method'] == 'glove_opposite_wrist' for f in features),
        state_counts=dict(Counter(f['hand_join']['state'] for f in features)),
        method_counts=dict(Counter(f['hand_join']['method'] for f in features)),
        raw_pose_changed=False, motion_values_imputed=False,
        hold_counts_as_stop_evidence=False, thresholds_validated=False)
    return measured


def hand_episodes(rows, measured, cfg, blocks):
    episodes = []
    for block_no, block in enumerate(blocks(rows, measured)):
        closed = []; opened = []; last_open = None; active = None
        for i in block:
            cue = measured['features'][i]['hand_join']; state = cue['state']
            if state == 'HOLD':
                closed = []; opened = []  # never initiate/confirm an episode using imputed evidence
                continue
            if state == 'UNKNOWN':
                if active is not None: active.update(close_end=i-1, end_reason='wrists_missing')
                active = None; closed = []; opened = []; last_open = None
            elif state == 'OPEN':
                opened.append(i); closed = []
                if len(opened) >= cfg['confirm_frames']:
                    last_open = i
                    if active is not None:
                        active.update(close_end=opened[0]-1, separation=opened[0], end_reason='hands_apart_candidate'); active = None
            elif state == 'CLOSE':
                closed.append(i); opened = []
                if active is None and len(closed) >= cfg['confirm_frames']:
                    start = closed[0]; visible = last_open is not None and start-last_open <= cfg['transition_memory_frames']
                    active = dict(block=block_no, block_start=block[0], block_end=block[-1], join=start,
                        join_transition_observed=visible, left_censored=not visible, separation=None,
                        close_end=block[-1], end_reason='block_end')
                    episodes.append(active)
            else:
                closed = []; opened = []
    for n, e in enumerate(episodes):
        nxt = next((x for x in episodes[n+1:] if x['block'] == e['block']), None)
        e['episode_end'] = nxt['join']-1 if nxt else e['block_end']
        if e['end_reason'] == 'wrists_missing': e['episode_end'] = min(e['episode_end'], e['close_end'])
    return episodes


def body_cue(row, feature, cfg, confidence, original):
    """Use glove center only for preparation geometry, never as an RTMPose joint."""
    cue = feature['hand_join']
    if cue['state'] != 'CLOSE':
        return dict(eligible=None, reason='hand_join_not_directly_observed', legal_set_confirmed=False)
    if cue['method'] == 'wrists':
        result = original(row, cfg, confidence)
        if result['eligible'] is not None or not cue.get('glove_close_observed'):
            return result
    proxies = cue.get('body_points') or cue.get('glove_body_points')
    if not proxies:
        return original(row, cfg, confidence)
    # A private temporary copy is used ONLY by the original torso-geometry formula.
    # Its wrist entries never reach motion, raw observations, rendering or release.
    proxy = copy.deepcopy(row)
    proxy['pitcher']['keypoints'] = [q for q in proxy['pitcher']['keypoints'] if q['name'] not in ('left_wrist', 'right_wrist')]
    for side, xy in zip(('left', 'right'), proxies):
        proxy['pitcher']['keypoints'].append(dict(name=side+'_wrist', observed=True, confidence=1., xy_pixels=xy))
    result = original(proxy, cfg, confidence)
    result.update(hand_location_source='glove_center_and_observed_opposite_wrist',
                  physical_hand_contact_verified=False)
    return result


def readiness(rows, measured, e, cfg, original_body, runs):
    cues = {i: body_cue(rows[i], measured['features'][i], cfg, measured['config']['joint_conf'], original_body)
            for i in range(e['join'], e['close_end']+1)}
    good = [i for i, c in cues.items() if c['eligible'] is True and measured['features'][i]['hand_join']['state'] == 'CLOSE']
    regions = []
    for run in runs(good):
        if len(run) < cfg['body_confirm_frames']: continue
        a, b = run[0], run[-1]
        joined = a == e['join'] and e['join_transition_observed']
        prior = list(range(a-cfg['body_confirm_frames'], a))
        entered = all(i in cues and cues[i]['eligible'] is False for i in prior)
        regions.append(dict(start=a, end=b, entry_observed=bool(joined or entered),
            entry_basis='visible_hand_join_in_body_band' if joined else 'body_enters_band_while_hands_joined' if entered else 'entry_unobserved',
            body_at_start=cues[a]))
    return dict(regions=regions, first_ready=regions[0]['start'] if regions else None,
        front_of_body='UNOBSERVABLE_FROM_2D_POSE', stop_used_for_readiness=False,
        unknown_body_frames=sum(c['eligible'] is None for c in cues.values()),
        rejected_body_frames=sum(c['eligible'] is False for c in cues.values()))


def install(features, phase):
    """Explicit per-child-process extension, versioned in the packet cache key."""
    if getattr(features, '_glove_join_installed', False): return
    old_measure = features.measure; old_summary = features.new_measurements
    old_analyse = features.analyse; old_hash = features.code_hash
    original_body = phase.body_cue
    import ball_evidence
    def measure(rows, cfg=None):
        return enrich(rows, ball_evidence.enrich(rows, old_measure(rows, cfg)))
    def analyse(rows, measured):
        result = old_analyse(rows, measured)
        result['hand_join_version'] = VERSION
        result['config'] = {**result['config'], 'close_gap': DEFAULTS['wrist_close_gap'], 'open_gap': DEFAULTS['wrist_open_gap']}
        return result
    def summary(rows, measured, analysis, anchors):
        result = old_summary(rows, measured, analysis, anchors)
        result['hand_join_evidence'] = copy.deepcopy(measured['hand_join_summary'])
        result['hand_join_evidence']['interpretation'] = '2D proximity candidates; missing joints are not zero motion; HOLD is not stop evidence.'
        result['ball_sequence'] = copy.deepcopy(measured['ball_sequence'])
        by_frame = {f['frame']: f['hand_join'] for f in measured['features']}
        for anchor in result['anchors']:
            cue = by_frame[anchor['frame']]
            anchor['hands_close_candidate'] = cue['state'] == 'CLOSE'
            anchor['hand_join'] = {k: cue[k] for k in ('state', 'method', 'inferred', 'opposite_wrist_box_gap')}
        return result
    features.measure = measure; features.analyse = analyse; features.new_measurements = summary
    features.code_hash = lambda: hashlib.sha256((old_hash()+hashlib.sha256(Path(__file__).read_bytes()+Path(ball_evidence.__file__).read_bytes()).hexdigest()).encode()).hexdigest()
    phase.hand_episodes = lambda rows, measured, cfg: hand_episodes(rows, measured, cfg, phase.blocks)
    phase.readiness = lambda rows, measured, e, cfg: readiness(rows, measured, e, cfg, original_body, phase._runs)
    features._glove_join_installed = True
