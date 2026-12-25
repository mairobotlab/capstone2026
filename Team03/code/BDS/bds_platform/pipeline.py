"""작업 처리: 영상 준비 → 관측(투수·관절) → 측정·입력 묶음 → 판정 → 설명. 한 번에 작업 하나씩 처리."""
import json, os, queue, shutil, subprocess, sys, threading, time, traceback, uuid
from datetime import datetime
from pathlib import Path
import cv2
import numpy as np

import explain
import detect_rules
import b07_rules
import b01_rules
import qwen_objects
import qwen_b01
import qwen_motion
import temporal_evidence
import cache_reuse
from judge import JudgeHolder, list_models

ROOT = Path(__file__).resolve().parent
CFG = json.loads((ROOT / 'config.json').read_text(encoding='utf-8'))
CODE = (ROOT / Path(CFG['bds_code']).expanduser()).resolve()
WORK = (ROOT / Path(CFG['bds_work']).expanduser()).resolve()
JOBS = ROOT / 'jobs'; JOBS.mkdir(exist_ok=True)
MODELS = ROOT / 'models'
DATA_CFG = json.loads((WORK / 'data' / 'metadata' / 'config.json').read_text(encoding='utf-8'))
TEST_OBS = CFG.get('test_observations')        # 로컬 점검용: 관측 대신 이 파일을 천천히 복사
STAGES = ['prepare', 'observe', 'measure', 'select', 'judge', 'done']


# ── 코드 사본: A = 원본 그대로, B = 실험 B와 같은 한 줄 변경 (손 모음 진입이 안 보여도 정지 후보 인정) ──
def code_copy(variant):
    if variant == 'A': return CODE
    if variant not in ('B', 'B_bridge'): raise ValueError('Unknown phase: ' + variant)
    dst = ROOT / 'runtime' / f'code_{variant}'
    if (dst / 'phase_core.py').exists(): return dst
    shutil.copytree(CODE, dst, ignore=shutil.ignore_patterns('work', '.venv*', '__pycache__', '*.zip', 'runs'))
    p = dst / 'phase_core.py'; s = p.read_text(encoding='utf-8')
    old = "            if not region['entry_observed']: continue"
    if s.count(old) != 1: raise RuntimeError('phase_core.py에서 실험 B 변경 위치를 찾지 못함')
    p.write_text(s.replace(old, "            pass  # [실험B] 손 모음 진입이 안 보여도 정지 후보 인정"), encoding='utf-8')
    return dst


def write_json(path, obj):
    tmp = Path(str(path) + '.tmp'); tmp.write_text(json.dumps(obj, ensure_ascii=False), encoding='utf-8'); tmp.replace(path)


class Job:
    def __init__(self, jid):
        self.id = jid; self.dir = JOBS / jid; self.path = self.dir / 'status.json'
        self.s = json.loads(self.path.read_text(encoding='utf-8')) if self.path.exists() else {}

    def update(self, **kw):
        self.s.update(kw); self.s['updated'] = time.time(); write_json(self.path, self.s)


# ── 관측 미리보기: 지금 처리한 프레임에 투수 상자와 관절을 그림 ─────────────────
BONES = [('left_shoulder', 'right_shoulder'), ('left_shoulder', 'left_elbow'), ('left_elbow', 'left_wrist'),
         ('right_shoulder', 'right_elbow'), ('right_elbow', 'right_wrist'), ('left_shoulder', 'left_hip'),
         ('right_shoulder', 'right_hip'), ('left_hip', 'right_hip'), ('left_hip', 'left_knee'), ('left_knee', 'left_ankle'),
         ('right_hip', 'right_knee'), ('right_knee', 'right_ankle'), ('head', 'neck'), ('neck', 'hip')]


def draw_preview(video, row, out):
    cap = cv2.VideoCapture(str(video)); cap.set(cv2.CAP_PROP_POS_FRAMES, row['source_frame_index_zero_based'])
    ok, frame = cap.read(); cap.release()
    if not ok: return
    th0 = max(2, int(frame.shape[0] / 360))
    for key, col, name in (('rubber_detections', (255, 255, 255), 'rubber'), ('glove_detections', (255, 200, 0), 'glove'), ('ball_detections', (0, 140, 255), 'ball')):
        for d in row.get(key) or []:
            a0, b0, a1, b1 = map(int, d['bbox']); cv2.rectangle(frame, (a0, b0), (a1, b1), col, th0)
            cv2.putText(frame, name, (a0, max(12, b0 - 4)), cv2.FONT_HERSHEY_SIMPLEX, .4 * th0, col, max(1, th0 - 1), cv2.LINE_AA)
    p = row.get('pitcher')
    if p:
        k = {q['name']: (q['xy_pixels'], q.get('confidence') or 0) for q in p.get('keypoints', []) if q.get('xy_pixels')}
        x1, y1, x2, y2 = map(int, p['bbox']); cv2.rectangle(frame, (x1, y1), (x2, y2), (60, 200, 255), 2)
        th = max(2, int(frame.shape[0] / 360))
        for a, b in BONES:
            if a in k and b in k:
                cv2.line(frame, tuple(map(int, k[a][0])), tuple(map(int, k[b][0])), (255, 255, 255) if min(k[a][1], k[b][1]) >= .6 else (90, 90, 255), th, cv2.LINE_AA)
        for n, (xy, c) in k.items():
            if n in ('nose', 'left_eye', 'right_eye', 'left_ear', 'right_ear'): continue
            cv2.circle(frame, tuple(map(int, xy)), th + 2, (90, 220, 90) if c >= .6 else (90, 90, 255), -1, cv2.LINE_AA)
        # 투수 확대 (오른쪽 아래)
        h = y2 - y1
        if h > 10:
            cx = (x1 + x2) / 2; cy = (y1 + y2) / 2; ch = h * 1.3; cw = ch * .75
            a0, b0 = int(max(0, cx - cw / 2)), int(max(0, cy - ch / 2)); a1, b1 = int(min(frame.shape[1], cx + cw / 2)), int(min(frame.shape[0], cy + ch / 2))
            crop = frame[b0:b1, a0:a1]
            if crop.size:
                H = frame.shape[0] // 2; W = int(crop.shape[1] * H / crop.shape[0])
                z = cv2.resize(crop, (W, H)); frame[-H - 10:-10, -W - 10:-10] = z
                cv2.rectangle(frame, (frame.shape[1] - W - 10, frame.shape[0] - H - 10), (frame.shape[1] - 10, frame.shape[0] - 10), (60, 200, 255), 2)
    scale = 960 / frame.shape[1]
    frame = cv2.resize(frame, (960, int(frame.shape[0] * scale)))
    cv2.imwrite(str(out) + '.tmp.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80]); os.replace(str(out) + '.tmp.jpg', out)


def last_row(path):
    try:
        with open(path, 'rb') as f:
            f.seek(0, 2); size = f.tell(); f.seek(max(0, size - 400_000)); tail = f.read()
        lines = [l for l in tail.split(b'\n') if l.strip()]
        for l in reversed(lines[:-1] if len(lines) > 1 else lines):
            try: return json.loads(l), tail.count(b'\n')
            except ValueError: continue
    except OSError: pass
    return None, 0


def count_lines(path):
    try:
        with open(path, 'rb') as f: return sum(buf.count(b'\n') for buf in iter(lambda: f.read(1 << 20), b''))
    except OSError: return 0


# ── 단계별 처리 ─────────────────────────────────────────────────────────────────
def prepare_video(job):
    src = job.dir / job.s['input_name']; dst = job.dir / 'data' / 'media' / 'clip.mp4'; dst.parent.mkdir(parents=True, exist_ok=True)
    start, end = job.s['options'].get('start'), job.s['options'].get('end')
    cap = cv2.VideoCapture(str(src))
    if not cap.isOpened(): raise ValueError('영상을 열 수 없음')
    fps = cap.get(cv2.CAP_PROP_FPS); n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    if not fps or fps <= 0 or fps > 240: fps = 30.0
    needs = start is not None or end is not None or src.suffix.lower() != '.mp4' or n <= 0
    if not needs:
        cap.release(); shutil.copyfile(src, dst)
    elif shutil.which('ffmpeg'):
        cap.release()
        cmd = ['ffmpeg', '-y', '-loglevel', 'error']
        if start is not None: cmd += ['-ss', str(start)]
        cmd += ['-i', str(src)]
        if end is not None: cmd += ['-t', str(max(.1, end - (start or 0)))]
        cmd += ['-r', f'{fps:.3f}', '-an', '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '17', '-pix_fmt', 'yuv420p', str(dst)]
        subprocess.run(cmd, check=True)
    else:  # ffmpeg가 없으면 OpenCV로 잘라 씀
        a = int((start or 0) * fps); b = int(end * fps) if end is not None else 10 ** 9
        vw = cv2.VideoWriter(str(dst), cv2.VideoWriter_fourcc(*'mp4v'), fps, (w, h)); i = 0
        while True:
            ok, fr = cap.read()
            if not ok or i > b: break
            if i >= a: vw.write(fr)
            i += 1
        vw.release(); cap.release()
    cap = cv2.VideoCapture(str(dst)); n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)); fps2 = cap.get(cv2.CAP_PROP_FPS)
    ok, first = cap.read(); cap.release()
    if not ok: raise ValueError('잘라낸 영상에서 프레임을 읽지 못함')
    cv2.imwrite(str(job.dir / 'preview.jpg'), cv2.resize(first, (960, int(first.shape[0] * 960 / first.shape[1]))))
    job.update(video=dict(frames=n, fps=round(fps2, 3), width=first.shape[1], height=first.shape[0], seconds=round(n / fps2, 2) if fps2 else None))


def observe(job, mcfg):
    total = max(job.s['video']['frames'], 1); video = job.dir / 'data' / 'media' / 'clip.mp4'
    folder = job.dir / 'cv_cache' / 'clip'; partial = folder / 'observations.partial.jsonl'; final = folder / 'observations.jsonl'
    if TEST_OBS:   # 로컬 점검: 관측 엔진 없이 준비된 관측 파일을 천천히 복사
        folder.mkdir(parents=True, exist_ok=True); lines = Path(TEST_OBS).read_text(encoding='utf-8').splitlines()
        with partial.open('w', encoding='utf-8') as f:
            for i, l in enumerate(lines):
                f.write(l + '\n')
                if i % 10 == 0:
                    f.flush(); job.update(observe=dict(done=i + 1, total=len(lines)))
                    if i % 20 == 0: draw_preview(video, json.loads(l), job.dir / 'live.jpg')
                    time.sleep(.05)
        partial.replace(final); return
    sys.path.insert(0, str(CODE)); from cv_environment import worker_python, worker_env
    manifest = job.dir / 'manifest.jsonl'
    manifest.write_text(json.dumps(dict(id='clip', visual=dict(kind='video', path='media/clip.mp4'))) + '\n', encoding='utf-8')
    settings = dict(data_root=str(job.dir / 'data'), cache_root=str(job.dir / 'cv_cache'), run_dir=str(job.dir / 'cv_report'),
                    model_cache=str(WORK / 'cv_models'), effective_manifest=str(manifest), selected_ids=['clip'],
                    measurements=mcfg, cv_config=DATA_CFG.get('cv_config', {}), rois={}, pivot_sides={})
    settings['ball_refinement'] = CFG.get('ball_refinement', {'enabled': True})
    settings['white_plate'] = CFG.get('white_plate', {'enabled': True})
    write_json(job.dir / 'cv_config.json', settings)
    py = worker_python(root=CODE)
    log = open(job.dir / 'cv_log.txt', 'w')
    if job.s['options'].get('source') == 'self':   # 직접 촬영: 투수 검출기 대신 가장 큰 사람
        cmd = [py, str(ROOT / 'self_cv_worker.py'), '--config', str(job.dir / 'cv_config.json'), '--code', str(CODE),
               '--person-weights', str(WORK / 'cv_models' / 'person' / CFG.get('person_weights', 'yolo11m.pt'))]
    else:
        cmd = [py, str(ROOT / 'object_cv_worker.py'), '--config', str(job.dir / 'cv_config.json'), '--code', str(CODE)]
    proc = subprocess.Popen(cmd, env=worker_env(py), cwd=str(CODE), stdout=log, stderr=subprocess.STDOUT)
    last = 0
    while proc.poll() is None:
        time.sleep(.8)
        p = partial if partial.exists() else final
        row, _ = last_row(p)
        done = count_lines(p)
        job.update(observe=dict(done=min(done, total), total=total))
        if row is not None and time.time() - last > .8:
            try: draw_preview(video, row, job.dir / 'live.jpg'); last = time.time()
            except Exception: pass
    log.close()
    if proc.returncode != 0 or not final.exists():
        reason = ''
        try:   # 실제 실패 이유는 cv_report.json에 있음
            fails = json.loads((job.dir / 'cv_report' / 'cv_report.json').read_text(encoding='utf-8')).get('failures') or []
            reason = '; '.join(f.get('error', '') for f in fails)
        except (OSError, ValueError): pass
        if 'Too few pitcher observations' in reason:
            hint = ('투수로 인식된 프레임이 12개 미만입니다. 중계 화면용 투수 검출기가 이 영상의 사람을 투수로 찾지 못했습니다. '
                    '직접 찍은 영상이면 촬영 방식을 "직접 촬영"으로 바꿔 다시 실행하세요.')
            raise Withheld(hint)
        tail = (job.dir / 'cv_log.txt').read_text(encoding='utf-8', errors='replace')[-600:]
        raise RuntimeError('관측 실패: ' + (reason or tail) + ('\n\n[로그 끝부분]\n' + tail if reason else ''))
    job.update(observe=dict(done=total, total=total))


def measure(job, model, mcfg):
    code = code_copy(model.get('phase', 'A'))
    r = subprocess.run([sys.executable, str(ROOT / 'build_packet_job.py'), '--code', str(code), '--job', str(job.dir),
                        '--measurements', json.dumps(mcfg), '--views', json.dumps(model.get('views')),
                        '--phase', model.get('phase', 'A')], capture_output=True, text=True, cwd=str(code))
    if r.returncode != 0:
        msg = (r.stderr or r.stdout)[-1200:]
        if 'No 16 contiguous pitcher frames' in msg or 'No continuous pitcher observations' in msg:
            raise Withheld('투수가 연속으로 잡힌 구간이 짧아 입력을 만들 수 없음')
        raise RuntimeError('측정 실패: ' + msg)
    folder = job.dir / 'packets' / 'clip'
    meas = json.loads((folder / 'measurements_full.json').read_text(encoding='utf-8'))
    phase = json.loads((folder / 'phase_analysis.json').read_text(encoding='utf-8'))
    feats = meas['features']; step = max(1, len(feats) // 700)
    frame_of = [f['frame'] for f in feats]
    def fr(i): return frame_of[i] if i is not None and 0 <= i < len(frame_of) else None
    series = dict(time_unit=meas['time_unit'], limit=meas['config']['low_motion_per_second' if meas['time_unit'] == 'encoded_second' else 'low_motion_per_source_frame'],
                  close_gap=phase['config']['close_gap'],
                  points=[dict(f=f['frame'], t=f['time_s'], gap=f['hand_gap'], **{g: (f['group_speed'] or {}).get(g) for g in ('torso', 'arms', 'legs')})
                          for f in feats[::step]],
                  low=[dict(a=fr(r['start']), b=fr(r['end'])) for r in meas['low_motion_runs']],
                  stops=[dict(a=fr(r['start']), b=fr(r['end'])) for r in phase['gated_low_motion_runs']],
                  episodes=[dict(join=fr(e['join']), end=fr(e['close_end']), main=fr(e['posture']['main_action_start']),
                                 posture=e['posture']['candidate']) for e in phase['episodes']])
    series['hand_join_version'] = meas.get('hand_join_summary', {}).get('version')
    series['glove_join_runs'] = []
    for f in feats:
        cue = f.get('hand_join', {})
        kind = 'observed' if cue.get('state') == 'CLOSE' and cue.get('method') == 'glove_opposite_wrist' else 'inferred' if cue.get('state') == 'HOLD' else None
        if kind:
            runs = series['glove_join_runs']
            if runs and runs[-1]['kind'] == kind and runs[-1]['b']+1 == f['frame']:
                runs[-1]['b'] = f['frame']
            else:
                runs.append(dict(a=f['frame'], b=f['frame'], kind=kind))
    write_json(job.dir / 'series.json', series)
    packet = json.loads((folder / 'packet.json').read_text(encoding='utf-8'))
    obs = [json.loads(l) for l in (job.dir / 'cv_cache' / 'clip' / 'observations.jsonl').read_text(encoding='utf-8').splitlines() if l.strip()]
    b01_cfg = dict(CFG.get('b01_rules') or {})
    # Missing detections cannot establish no throw, for any model profile.
    b01_cfg['no_ball_enabled'] = False
    det = detect_rules.summarize(obs, feats, phase, CFG.get('detect_rules'), CFG.get('b07_rules'), b01_cfg)
    write_json(job.dir / 'b07_rules.json', det['b07'])
    write_json(job.dir / 'b01_rules.json', det['b01'])
    write_json(job.dir / 'detections.json', det)
    # Keep the cached C packet and its receipt intact. This is the exact packet
    # passed to Qwen; detector-written clause verdicts are not input features.
    if model.get('kind') == 'qwen' and model.get('object_context', True):
        packet = qwen_objects.augment(packet, obs, meas, phase, CFG.get('detect_rules'))
    if model.get('b01_decision') == 'qwen':
        packet = qwen_b01.augment(packet,det,job.s['options'])
    if model.get('motion_sequence'):
        packet = temporal_evidence.augment(packet, obs, meas, phase, job.dir, job.s['options'], model.get('sequence_image_budget',24))
    if model.get('views'):
        packet['images'] = [im for im in packet['images'] if im['view'] in model['views']]
    write_json(job.dir / 'qwen_packet.json', packet)
    try: evidence_video(job, obs, phase, feats, det.get('b07'), det.get('b01'))
    except Exception as e: print('근거 영상 실패:', e)
    job.update(images=[dict(path='packets/' + im['path'], view=im['view'], frame=im.get('frame'), t=im.get('time_s'),window_id=im.get('window_id')) for im in packet['images']])
    return packet, {f['frame']: f['time_s'] for f in feats}, det


def evidence_video(job, obs, phase, feats=None, b07=None, b01=None):
    """근거 영상: 손 모음 1초 전 ~ 투구 시작 2초 뒤. 관절 + 공·글러브·투수판 상자 + 상태 글자. ffmpeg가 없으면 만들지 않음."""
    if not shutil.which('ffmpeg'): return
    feats_ball_sep = {i: f['ball_separation_candidate'] for i, f in enumerate(feats or []) if f.get('ball_separation_candidate')}
    e = detect_rules.focus(phase); n = len(obs)
    video = job.dir / 'data' / 'media' / 'clip.mp4'; cap = cv2.VideoCapture(str(video)); fps = cap.get(cv2.CAP_PROP_FPS) or 30
    if e is not None:
        a = max(0, e['join'] - int(fps)); end = e['posture']['main_action_start'] or e['close_end']; b = min(n - 1, end + int(2 * fps))
    else:
        a, b = 0, n - 1
    rule_events = [x for x in (b07 or {}).get('events', []) if x['state'] == 'MATCH']
    if rule_events:
        by_frame = {r['source_frame_index_zero_based']: i for i, r in enumerate(obs)}
        event = rule_events[0]
        a = max(0, event['onset_index'] - int(fps))
        b = min(n - 1, by_frame[event['confirmed']['frame']] + int(fps))
    b07_frames = {i for x in rule_events for i, r in enumerate(obs) if x['onset']['frame'] <= r['source_frame_index_zero_based'] <= x['confirmed']['frame']}
    aborts = [x for x in (b01 or {}).get('events', []) if x['state'] == 'MATCH']
    b01_frames = {i for x in aborts for i, r in enumerate(obs) if x['onset']['frame'] <= r['source_frame_index_zero_based'] <= x['return_end']['frame']}
    if aborts:
        by_frame = {r['source_frame_index_zero_based']: i for i, r in enumerate(obs)}
        a = max(0, by_frame[aborts[0]['onset']['frame']] - int(fps))
        b = min(n - 1, by_frame[aborts[0]['return_end']['frame']] + int(fps))
    b = min(b, a + int(25 * fps))
    joined = [False] * n
    for x in phase['episodes']:
        for i in range(x['join'], x['close_end'] + 1): joined[i] = True
    if feats and all('hand_join' in f for f in feats):
        joined = [f['hand_join']['state'] == 'CLOSE' for f in feats]
    stops = {i for x in phase['episodes'] for r in x['pre_action_low_motion_runs'] for i in range(r['start'], r['end'] + 1)}
    mains = {x['posture']['main_action_start'] for x in phase['episodes'] if x['posture']['main_action_start'] is not None}
    W, H = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    scale = min(1.0, 1280 / W); OW, OH = int(W * scale) // 2 * 2, int(H * scale) // 2 * 2
    out = job.dir / 'evidence.mp4'; tmp = job.dir / 'evidence.tmp.mp4'
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{OW}x{OH}', '-r', f'{fps:.3f}', '-i', '-',
                           '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '23', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(tmp)], stdin=subprocess.PIPE)
    F = cv2.FONT_HERSHEY_SIMPLEX
    def label(img, t, org, col, sc=.7):
        (w, h), base = cv2.getTextSize(t, F, sc, 2); x, y = org
        sub = img[max(0, y - h - 6):y + base + 3, max(0, x - 4):x + w + 4]
        if sub.size: sub[:] = (sub * .3).astype(np.uint8)
        cv2.putText(img, t, org, F, sc, col, 2, cv2.LINE_AA)
    i = 0
    while True:
        ok, frame = cap.read()
        if not ok or i > b: break
        if i >= a:
            row = obs[i]; th = max(2, int(H / 360))
            for key, col, name in (('rubber_detections', (255, 255, 255), 'rubber'), ('glove_detections', (255, 200, 0), 'glove'), ('ball_detections', (0, 140, 255), 'ball')):
                for d in row.get(key) or []:
                    x0, y0, x1, y1 = map(int, d['bbox']); cv2.rectangle(frame, (x0, y0), (x1, y1), col, th)
                    cv2.putText(frame, name, (x0, max(14, y0 - 5)), F, .5 * th, col, th, cv2.LINE_AA)
            p = row.get('pitcher')
            if p:
                k = {q['name']: (q['xy_pixels'], q.get('confidence') or 0) for q in p.get('keypoints', []) if q.get('xy_pixels')}
                for u, v in BONES:
                    if u in k and v in k: cv2.line(frame, tuple(map(int, k[u][0])), tuple(map(int, k[v][0])), (240, 240, 240) if min(k[u][1], k[v][1]) >= .6 else (90, 90, 255), th, cv2.LINE_AA)
                for nm, (xy, c) in k.items():
                    if nm in ('nose', 'left_eye', 'right_eye', 'left_ear', 'right_ear'): continue
                    cv2.circle(frame, tuple(map(int, xy)), th + 2, (90, 220, 90) if c >= .6 else (90, 90, 255), -1, cv2.LINE_AA)
            frame = cv2.resize(frame, (OW, OH))
            t = row.get('timestamp_s'); y = 34
            label(frame, f"frame {row['source_frame_index_zero_based']}" + (f'  {t:.2f}s' if t is not None else ''), (14, y), (240, 240, 240)); y += 34
            for on, txt_, col in ((joined[i], 'HANDS JOINED', (90, 220, 90)), (i in stops, 'STOP', (0, 220, 255)), (i in mains, 'PITCH START', (90, 90, 255)), (i in b07_frames, 'OFF-PLATE MOTION', (0, 180, 255)), (i in b01_frames, 'ABORTED START', (80, 100, 255)),
                                  (bool(feats_ball_sep.get(i)), 'BALL RELEASE CANDIDATE', (0, 140, 255))):
                if on: label(frame, txt_, (14, y), col); y += 34
            ff.stdin.write(frame.tobytes())
        i += 1
    cap.release(); ff.stdin.close(); ff.wait()
    if tmp.exists(): tmp.replace(out); job.update(evidence_video='evidence.mp4')


class Withheld(Exception): pass


class Runner:
    def __init__(self):
        self.q = queue.Queue(); self.holder = JudgeHolder(CODE, DATA_CFG['settings'])
        threading.Thread(target=self.loop, daemon=True).start()

    def models(self): return list_models(MODELS)

    def preload(self, model_id):
        self.q.put(('preload', model_id))

    def submit(self, jid): self.q.put(('job', jid))

    def loop(self):
        while True:
            kind, arg = self.q.get()
            try:
                if kind == 'preload':
                    m = next((x for x in self.models() if x['id'] == arg and x.get('ready')), None)
                    if m: self.holder.get(m)
                else:
                    self.run(Job(arg))
            except Exception:
                traceback.print_exc()

    def run(self, job):
        o = job.s['options']; m = next((x for x in self.models() if x['id'] == o['model']), None)
        if m is None or not m.get('ready'): job.update(state='error', error='모델을 찾을 수 없음: ' + o['model']); return
        mcfg = {**DATA_CFG['measurements'], **(m.get('measurements') or {})}
        try:
            job.update(state='running', stage='prepare', started=time.time())
            if job.s.get('reuse_observations'):
                cache_reuse.verify(job.dir)
                job.update(stage='observe',observe=dict(done=job.s['video']['frames'],total=job.s['video']['frames'],reused=True))
            else:
                prepare_video(job)
                job.update(stage='observe'); observe(job, mcfg)
            job.update(stage='measure'); packet, times, det = measure(job, m, mcfg)
            job.update(stage='select', series=True)
            job.update(stage='judge')
            t0 = time.time(); judge = self.holder.get(m)
            p = judge.p_balk(packet, job.dir / 'packets')
            th = m['thresholds']
            if m.get('motion_sequence'):
                scores={'B01':None,'B13':None}
                if qwen_b01.should_query(p,th,o.get('runners')):
                    scores={'B01':judge.p_b01(packet,job.dir/'packets'),'B13':judge.p_b13(packet,job.dir/'packets')}
                decision=qwen_motion.combine(p,scores,th,o.get('runners'),det['b07'])
                write_json(job.dir/'qwen_motion_decision.json',dict(p_balk=p,thresholds=th,adapter_retrained=False,**decision))
            elif m.get('b01_decision') == 'qwen':
                p01 = (judge.p_b01(packet, job.dir/'packets')
                       if qwen_b01.should_query(p, th, o.get('runners')) else None)
                decision=qwen_b01.combine(p,p01,th,o.get('runners'),det['b07'])
                write_json(job.dir/'qwen_b01_decision.json',dict(p_balk=p,
                    thresholds=th,prompt_version=qwen_b01.VERSION,adapter_retrained=False,**decision))
            else:
                decision = b07_rules.combine(p, th, o.get('runners'), det['b07'], det.get('b01'))
            write_json(job.dir / 'decision.json', dict(p_balk=p, b07_version=b07_rules.VERSION, b01_version=b01_rules.VERSION,
                b01_policy_version=((det.get('b01') or {}).get('no_ball_policy') or {}).get('version'), **decision))
            tier = decision['tier']
            ex = explain.build(packet, times, tier, o, det, decision=decision)
            if m.get('motion_sequence'):ex=qwen_motion.explain_result(ex,packet,decision)
            object_context_used = 'object_observations' in packet['measurements']
            if o.get('source') == 'self':
                ex['notes'].insert(0, '직접 촬영 영상: 사람 검출기로 가장 큰 사람을 투수로 사용. 학습 데이터(중계 화면·스튜디오)와 촬영 구도가 달라 판정 정확도 근거 없음')
            job.update(stage='done', state='done', finished=time.time(),
                       result=dict(p_balk=round(p, 4), thresholds=th, **decision,
                                   b07_rule=det['b07'], b01_rule=det.get('b01'),
                                   model=m.get('name', m['id']), model_kind=m.get('kind'),
                                   object_context_used=object_context_used,
                                   object_input_version=qwen_objects.VERSION if object_context_used else None,
                                   thresholds_revalidated_for_object_input=False if object_context_used else None,
                                   judge_seconds=round(time.time() - t0, 1), **ex))
        except Withheld as w:
            job.update(stage='done', state='done', finished=time.time(),
                       result=dict(tier='withheld', p_balk=None, reason=str(w), facts=[], clauses=[], notes=[], markers=[], model=m.get('name', m['id'])))
        except Exception as e:
            traceback.print_exc(); job.update(state='error', error=str(e)[-1500:])


def new_job(filename, options):
    jid = datetime.now().strftime('%m%d_%H%M%S_') + uuid.uuid4().hex[:4]
    d = JOBS / jid; d.mkdir(parents=True)
    ext = Path(filename).suffix.lower() or '.mp4'
    if ext not in ('.mp4', '.mov', '.webm', '.mkv', '.avi', '.m4v'): ext = '.mp4'
    job = Job(jid); job.update(id=jid, state='queued', stage='prepare', created=time.time(), filename=filename,
                               input_name='input' + ext, options=options)
    return job
