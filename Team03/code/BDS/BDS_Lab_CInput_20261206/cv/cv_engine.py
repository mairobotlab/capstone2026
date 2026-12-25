"""Pitcher-only RTMPose observations and conservative rule-review evidence.

This module never emits training labels or an automatic final balk decision.
Heavy CV dependencies are imported only when the engine is constructed.
"""
from collections import Counter
from dataclasses import dataclass, asdict
from datetime import datetime, timezone
from pathlib import Path, PurePosixPath
import hashlib
import importlib.metadata
import json
import math
import re
import shutil
import stat
import subprocess
import time
import urllib.request
import uuid
from zipfile import ZipFile

import numpy as np

COCO17 = ['nose', 'left_eye', 'right_eye', 'left_ear', 'right_ear',
          'left_shoulder', 'right_shoulder', 'left_elbow', 'right_elbow',
          'left_wrist', 'right_wrist', 'left_hip', 'right_hip',
          'left_knee', 'right_knee', 'left_ankle', 'right_ankle']
HALPE26 = COCO17 + ['head', 'neck', 'hip', 'left_big_toe', 'right_big_toe',
                    'left_small_toe', 'right_small_toe', 'left_heel', 'right_heel']
AIHUB24 = ['head', 'eye_right', 'eye_left', 'neck', 'chest', 'right_shoulder',
           'left_shoulder', 'right_elbow', 'left_elbow', 'right_wrist', 'left_wrist',
           'right_fingertips', 'left_fingertips', 'waist', 'right_hip', 'left_hip',
           'right_knee', 'left_knee', 'right_ankle', 'left_ankle', 'right_tiptoe',
           'left_tiptoe', 'right_heel', 'left_heel']
MOTION_JOINTS = ['left_shoulder', 'right_shoulder', 'left_elbow', 'right_elbow',
                'left_wrist', 'right_wrist', 'left_hip', 'right_hip',
                'left_knee', 'right_knee', 'left_ankle', 'right_ankle']
EDGES = [('left_shoulder', 'right_shoulder'), ('left_shoulder', 'left_elbow'),
         ('left_elbow', 'left_wrist'), ('right_shoulder', 'right_elbow'),
         ('right_elbow', 'right_wrist'), ('left_shoulder', 'left_hip'),
         ('right_shoulder', 'right_hip'), ('left_hip', 'right_hip'),
         ('left_hip', 'left_knee'), ('left_knee', 'left_ankle'),
         ('right_hip', 'right_knee'), ('right_knee', 'right_ankle'),
         ('left_ankle', 'left_heel'), ('right_ankle', 'right_heel'),
         ('left_heel', 'left_big_toe'), ('right_heel', 'right_big_toe'),
         ('left_heel', 'left_tiptoe'), ('right_heel', 'right_tiptoe')]
BASEBALLCV_COMMIT = '39c31b8f965f6c98b9da128c7105237ed9c88d25'
ASSETS = {
    'pitcher': {
        'filename': 'pitcher_hitter_catcher_detector_v3.pt',
        'url': 'https://data.balldatalab.com/index.php/s/KP5ZqJKEfjQ785X/download/pitcher_hitter_catcher_detector_v3.pt',
        'registry_path': 'models/od/YOLO/pitcher_hitter_catcher_detector/model_weights/pitcher_hitter_catcher_detector_v3.txt',
    },
    'objects': {
        'filename': 'glove_tracking_v4_YOLOv11.pt',
        'url': 'https://data.balldatalab.com/index.php/s/BwwWJbSsesFSBDa/download/glove_tracking_v4_YOLOv11.pt',
        'registry_path': 'models/od/YOLO/glove_tracking/model_weights/glove_tracking.txt',
    },
}


@dataclass
class CVConfig:
    pitcher_imgsz: int = 960
    object_imgsz: int = 1280
    detection_conf: float = 0.15
    pitcher_selection_conf: float = 0.45
    object_conf: float = 0.25
    keypoint_conf: float = 0.35
    ambiguity_margin: float = 0.15
    max_lost_frames: int = 12
    pose_kind: str = 'halpe26'
    custom_pose_onnx: str = ''
    custom_pose_meta: str = ''
    device: int = 0
    scene_change_threshold: float = 0.35
    min_rubber_width_px: float = 16.0
    min_rubber_height_px: float = 3.0
    min_rubber_conf: float = 0.40


def sha256_file(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda: f.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def write_json(path, data):
    Path(path).write_text(json.dumps(data, ensure_ascii=False, indent=2,
                                    allow_nan=False), encoding='utf-8')


def safe_extract_zip(source, destination, max_bytes=12 * 1024**3):
    """Validate every member before extracting into a new, private directory."""
    destination = Path(destination)
    if destination.exists():
        raise FileExistsError(destination)
    with ZipFile(source) as archive:
        members = archive.infolist()
        if len(members) > 200000 or sum(m.file_size for m in members) > max_bytes:
            raise ValueError('Archive exceeds extraction budget')
        names = set()
        for m in members:
            p = PurePosixPath(m.filename)
            if (not p.parts or p.is_absolute() or '..' in p.parts
                    or '\\' in m.orig_filename or ':' in m.filename
                    or stat.S_ISLNK(m.external_attr >> 16) or m.flag_bits & 1):
                raise ValueError('Unsafe archive member: ' + m.filename)
            key = p.as_posix().rstrip('/').casefold()
            if key in names:
                raise ValueError('Duplicate archive member: ' + m.filename)
            names.add(key)
        destination.mkdir(parents=True)
        archive.extractall(destination)
    return destination


def download_asset(key, cache):
    spec = ASSETS[key]
    cache = Path(cache)
    cache.mkdir(parents=True, exist_ok=True)
    target = cache / spec['filename']
    receipt = target.with_suffix('.provenance.json')
    if target.exists():
        if not receipt.is_file():
            raise ValueError(f'Unverified cache file: {target}; use a new MODEL_CACHE directory')
        record = json.loads(receipt.read_text(encoding='utf-8'))
        if record['url'] != spec['url'] or record['sha256'] != sha256_file(target):
            raise ValueError('Cached checkpoint provenance mismatch: ' + str(target))
        return target
    temporary = target.with_suffix('.part-' + uuid.uuid4().hex)
    try:
        request = urllib.request.Request(spec['url'], headers={'User-Agent': 'BDS-CV/1.0'})
        with urllib.request.urlopen(request, timeout=60) as response, temporary.open('xb') as out:
            if 'text/html' in response.headers.get('Content-Type', '').lower():
                raise ValueError('Model server returned HTML instead of weights')
            size = 0
            while block := response.read(1024 * 1024):
                size += len(block)
                if size > 1024**3:
                    raise ValueError('Unexpected checkpoint size')
                out.write(block)
        with temporary.open('rb') as f:
            signature = f.read(4)
        if size < 100000 or not (signature.startswith(b'PK') or signature.startswith(b'\x80')):
            raise ValueError('Downloaded content is not a PyTorch checkpoint')
        temporary.replace(target)
        write_json(receipt, {**spec, 'sha256': sha256_file(target),
                            'registry_commit': BASEBALLCV_COMMIT,
                            'downloaded_utc': datetime.now(timezone.utc).isoformat(),
                            'hash_note': 'Locally recorded hash, not a publisher-signed checksum'})
        return target
    finally:
        if temporary.exists():
            temporary.unlink()


def normalized_name(name):
    return re.sub(r'[^a-z0-9]', '', str(name).lower())


def find_class(names, choices):
    names = dict(enumerate(names)) if isinstance(names, list) else names
    matched = [int(i) for i, name in names.items() if normalized_name(name) in choices]
    if len(matched) != 1:
        raise ValueError(f'Cannot resolve class {choices}; actual classes={names}')
    return matched[0]


def validate_roi(roi):
    if roi is None:
        return
    if len(roi) != 4 or not all(math.isfinite(v) for v in roi):
        raise ValueError('ROI must have four finite normalized coordinates')
    if not (0 <= roi[0] < roi[2] <= 1 and 0 <= roi[1] < roi[3] <= 1):
        raise ValueError('ROI must be [left, top, right, bottom] within [0,1]')


def box_iou(a, b):
    intersection = max(0, min(a[2], b[2]) - max(a[0], b[0])) * max(0, min(a[3], b[3]) - max(a[1], b[1]))
    union = (a[2]-a[0])*(a[3]-a[1]) + (b[2]-b[0])*(b[3]-b[1]) - intersection
    return intersection / union if union > 0 else 0.0


class PitcherSelector:
    """Select among PHC pitcher tracks, never among arbitrary people by size."""
    def __init__(self, config):
        self.config = config
        self.reset()

    def reset(self):
        self.track_id = None
        self.last_box = None
        self.lost = 0

    def select(self, candidates, width, height, roi=None):
        validate_roi(roi)
        eligible = []
        for item in candidates:
            if item['confidence'] < self.config.pitcher_selection_conf or item['track_id'] is None:
                continue
            a, b, c, d = item['bbox']
            if roi is not None and not (roi[0] <= (a+c)/(2*width) <= roi[2]
                                        and roi[1] <= (b+d)/(2*height) <= roi[3]):
                continue
            eligible.append(item)
        if self.track_id is not None:
            same = [c for c in eligible if c['track_id'] == self.track_id]
            if len(same) == 1 and box_iou(same[0]['bbox'], self.last_box) >= 0.05:
                self.last_box = same[0]['bbox']
                self.lost = 0
                return same[0], 'locked_pitcher_track'
            self.lost += 1
            if self.lost <= self.config.max_lost_frames:
                return None, 'pitcher_track_lost'
            self.reset()
        eligible.sort(key=lambda c: c['confidence'], reverse=True)
        if not eligible:
            return None, 'no_confident_pitcher_track'
        if len(eligible) > 1 and eligible[0]['confidence'] - eligible[1]['confidence'] < self.config.ambiguity_margin:
            return None, 'ambiguous_pitcher_candidates'
        chosen = eligible[0]
        self.track_id, self.last_box = chosen['track_id'], chosen['bbox']
        return chosen, 'pitcher_class_and_roi' if roi is not None else 'pitcher_class'


def serialize_keypoints(xy, scores, names, width, height, threshold):
    if len(xy) != len(names) or len(scores) != len(names):
        raise ValueError('Pose schema mismatch; COCO17/Halpe26/AIHub24 are not interchangeable')
    points = []
    for name, coords, score in zip(names, xy, scores):
        x, y, score = float(coords[0]), float(coords[1]), float(score)
        valid = math.isfinite(x) and math.isfinite(y) and math.isfinite(score)
        observed = valid and score >= threshold and 0 <= x < width and 0 <= y < height
        points.append({'name': name, 'observed': bool(observed),
                       'confidence': score if math.isfinite(score) else None,
                       'xy_pixels': [x, y] if observed else None,
                       'xy_normalized': [x/width, y/height] if observed else None})
    return points


def point_box_gap(point, box):
    dx = max(box[0]-point[0], 0, point[0]-box[2])
    dy = max(box[1]-point[1], 0, point[1]-box[3])
    return math.hypot(dx, dy)


def foot_rubber_evidence(pitcher, rubbers, config):
    result = {'rubber_candidate': None, 'quality_ok': False, 'left_gap_px': None,
              'right_gap_px': None, 'contact_state': 'UNKNOWN',
              'note': '2D keypoint-to-box gap is not physical foot contact'}
    if pitcher is None or not rubbers:
        return result
    box = pitcher['bbox']
    anchor = [(box[0]+box[2])/2, box[3]]
    ranked = sorted(rubbers, key=lambda r: point_box_gap(anchor, r['bbox']))
    best = ranked[0]
    if len(ranked) > 1 and abs(point_box_gap(anchor, best['bbox']) - point_box_gap(anchor, ranked[1]['bbox'])) < 10:
        return result
    result['rubber_candidate'] = best
    a, b, c, d = best['bbox']
    result['quality_ok'] = bool(best['confidence'] >= config.min_rubber_conf
                                and c-a >= config.min_rubber_width_px
                                and d-b >= config.min_rubber_height_px
                                and point_box_gap(anchor, best['bbox']) < box[3]-box[1])
    points = {p['name']: p['xy_pixels'] for p in pitcher['keypoints'] if p['observed']}
    for side in ('left', 'right'):
        heel = points.get(side + '_heel')
        toe = points.get(side + '_big_toe', points.get(side + '_tiptoe'))
        if heel is not None and toe is not None:
            result[side + '_gap_px'] = min(point_box_gap(heel, best['bbox']), point_box_gap(toe, best['bbox']))
    return result


class PitcherCVEngine:
    def __init__(self, model_cache, config=None):
        import cv2
        import torch
        import onnxruntime as ort
        from ultralytics import YOLO
        from rtmlib import RTMPose, BodyWithFeet, Body
        self.cv2, self.torch = cv2, torch
        self.config = config or CVConfig()
        cfg = self.config
        if not torch.cuda.is_available():
            raise RuntimeError('Select a Colab GPU runtime first')
        if hasattr(ort, 'preload_dlls'):
            ort.preload_dlls()
        if 'CUDAExecutionProvider' not in ort.get_available_providers():
            raise RuntimeError('onnxruntime-gpu CUDA provider unavailable; restart after installation')
        self.paths = {key: download_asset(key, model_cache) for key in ASSETS}
        self.phc, self.objects = YOLO(str(self.paths['pitcher'])), YOLO(str(self.paths['objects']))
        self.pitcher_class = find_class(self.phc.names, {'pitcher'})
        self.ball_class = find_class(self.objects.names, {'ball', 'baseball'})
        self.rubber_class = find_class(self.objects.names, {'rubber', 'pitchersrubber', 'pitchingrubber', 'pitcherrubber', 'pitchersplate'})
        print('PHC classes:', self.phc.names)
        print('Object classes:', self.objects.names)
        glove_ids=[int(i) for i,n in self.objects.names.items()
                   if normalized_name(n) in {'glove','baseballglove','mitt','catchersmitt','catchermitt'}]
        self.glove_class=glove_ids[0] if len(glove_ids)==1 else None
        print('Used classes: pitcher / ball / rubber; optional glove class:',self.glove_class)
        if cfg.custom_pose_onnx:
            meta = json.loads(Path(cfg.custom_pose_meta).read_text(encoding='utf-8'))
            self.keypoint_names = list(meta['keypoint_names'])
            if self.keypoint_names not in (COCO17, HALPE26, AIHUB24):
                raise ValueError('Unsupported custom pose joint schema')
            pose_path = str(Path(cfg.custom_pose_onnx))
            if not Path(pose_path).is_file():
                raise FileNotFoundError(pose_path)
            self.pose_input = tuple(meta['model_input_size_wh'])
        else:
            if cfg.pose_kind not in ('halpe26', 'coco17'):
                raise ValueError('pose_kind must be halpe26 or coco17')
            spec = (BodyWithFeet if cfg.pose_kind == 'halpe26' else Body).MODE['balanced']
            pose_path, self.pose_input = spec['pose'], tuple(spec['pose_input_size'])
            self.keypoint_names = HALPE26 if cfg.pose_kind == 'halpe26' else COCO17
        self.pose = RTMPose(pose_path, model_input_size=self.pose_input,
                           backend='onnxruntime', device='cuda')
        if 'CUDAExecutionProvider' not in self.pose.session.get_providers():
            raise RuntimeError('RTMPose is not running on CUDA')
        self.tracker_yaml = Path(model_cache) / 'bds_bytetrack.yaml'
        write_json(self.tracker_yaml, {'tracker_type': 'bytetrack', 'track_high_thresh': 0.35,
                   'track_low_thresh': 0.1, 'new_track_thresh': 0.45, 'track_buffer': 30,
                   'match_thresh': 0.8, 'fuse_score': True})
        self.selector = PitcherSelector(cfg)
        self.reset()

    def reset(self):
        self.selector.reset()
        for tracker in getattr(getattr(self.phc, 'predictor', None), 'trackers', []):
            tracker.reset()
        self.previous_thumbnail = None
        self.scene_id = 0
        self.roi_invalidated = False

    def synchronize(self):
        self.torch.cuda.synchronize(self.config.device)

    def unpack_detections(self, result):
        boxes = result.boxes
        if boxes is None or len(boxes) == 0:
            return []
        ids = boxes.id.cpu().tolist() if boxes.is_track else [None] * len(boxes)
        return [{'bbox': list(map(float, box)), 'confidence': float(score),
                 'class_id': int(cls), 'track_id': int(tid) if tid is not None else None}
                for box, score, cls, tid in zip(boxes.xyxy.cpu().tolist(), boxes.conf.cpu().tolist(),
                                              boxes.cls.cpu().tolist(), ids)]

    def step(self, frame, frame_index, timestamp_s, roi=None, force_reset=False):
        cv2, cfg = self.cv2, self.config
        height, width = frame.shape[:2]
        thumb = cv2.resize(frame, (64, 36)).astype(np.float32) / 255
        delta = float(np.mean(np.abs(thumb-self.previous_thumbnail))) if self.previous_thumbnail is not None else 0.0
        cut = force_reset or delta > cfg.scene_change_threshold
        if cut:
            self.selector.reset()
            for tracker in getattr(getattr(self.phc, 'predictor', None), 'trackers', []):
                tracker.reset()
            self.scene_id += 1
            self.roi_invalidated = roi is not None
        self.previous_thumbnail = thumb
        self.synchronize()
        start = time.perf_counter()
        detected = self.phc.track(frame, persist=True, tracker=str(self.tracker_yaml),
                                 classes=[self.pitcher_class], conf=cfg.detection_conf,
                                 imgsz=cfg.pitcher_imgsz, device=cfg.device, verbose=False)[0]
        candidates = self.unpack_detections(detected)
        candidates = [c for c in candidates if c['class_id'] == self.pitcher_class]
        selected, method = self.selector.select(candidates, width, height,
                                                None if self.roi_invalidated else roi)
        self.synchronize()
        after_detection = time.perf_counter()
        pitcher = None
        # Never call RTMPose with an empty list: rtmlib treats it as a full-frame person.
        if selected is not None:
            xy, scores = self.pose(frame, bboxes=[selected['bbox']])
            if len(xy) != 1:
                raise ValueError('Expected one pitcher pose')
            pitcher = {**selected, 'role': 'pitcher_candidate', 'identity_verified': False,
                       'keypoints': serialize_keypoints(xy[0], scores[0], self.keypoint_names,
                                                       width, height, cfg.keypoint_conf)}
        self.synchronize()
        after_pose = time.perf_counter()
        obj = self.objects.predict(frame, classes=[self.ball_class, self.rubber_class]+([self.glove_class] if self.glove_class is not None else []),
                                   conf=cfg.object_conf, imgsz=cfg.object_imgsz,
                                   device=cfg.device, verbose=False)[0]
        detections = self.unpack_detections(obj)
        balls = [x for x in detections if x['class_id'] == self.ball_class]
        rubbers = [x for x in detections if x['class_id'] == self.rubber_class]
        self.synchronize()
        end = time.perf_counter()
        return {'source_frame_index_zero_based': int(frame_index), 'timestamp_s': float(timestamp_s),
                'scene_id': self.scene_id, 'scene_change_suspected': bool(cut),
                'scene_change_score': delta, 'manual_roi_invalidated': self.roi_invalidated,
                'pitcher_selection_method': method, 'pitcher_candidate_count': len(candidates),
                'pitcher': pitcher, 'pose_people_count': int(pitcher is not None),
                'ball_detections': balls, 'rubber_detections': rubbers,
                'glove_detections': [x for x in detections if x['class_id']==self.glove_class],
                'ball_possession': 'UNKNOWN',
                'foot_rubber': foot_rubber_evidence(pitcher, rubbers, cfg),
                'balk_decision': None,
                'timing_ms': {'pitcher_detector_tracker': 1000*(after_detection-start),
                              'pose': 1000*(after_pose-after_detection),
                              'objects': 1000*(end-after_pose), 'cv_total': 1000*(end-start)}}


def motion_features(previous, current):
    empty = {'motion_p90_body_heights_s': None, 'hand_distance_body_heights': None,
             'motion_joint_count': 0}
    pitcher = current['pitcher']
    if pitcher is None:
        return empty
    points = {p['name']: p['xy_pixels'] for p in pitcher['keypoints'] if p['observed']}
    height = pitcher['bbox'][3] - pitcher['bbox'][1]
    if height <= 1:
        return empty
    if 'left_wrist' in points and 'right_wrist' in points:
        empty['hand_distance_body_heights'] = math.dist(points['left_wrist'], points['right_wrist']) / height
    if previous is None or previous['pitcher'] is None or previous['scene_id'] != current['scene_id']:
        return empty
    old_pitcher = previous['pitcher']
    if old_pitcher['track_id'] != pitcher['track_id'] or current['scene_change_suspected']:
        return empty
    dt = current['timestamp_s'] - previous['timestamp_s']
    if not 0 < dt <= 0.15:
        return empty
    old = {p['name']: p['xy_pixels'] for p in old_pitcher['keypoints'] if p['observed']}
    names = [n for n in MOTION_JOINTS if n in points and n in old]
    # Require both wrists and broad body coverage; feet alone cannot establish a stop.
    if len(names) < 10 or not all(n in names for n in ('left_wrist', 'right_wrist')):
        return empty
    scale = (height + old_pitcher['bbox'][3] - old_pitcher['bbox'][1]) / 2
    speeds = [math.dist(old[n], points[n]) / scale / dt for n in names]
    empty.update({'motion_p90_body_heights_s': float(np.quantile(speeds, .9)),
                  'motion_joint_count': len(names)})
    return empty


def pause_intervals(rows, threshold=.08, min_duration=.15):
    """Engineering low-motion segments, not an official complete-stop definition."""
    intervals, start, previous = [], None, None
    def finish():
        if start is not None and previous['timestamp_s'] - start['timestamp_s'] >= min_duration:
            intervals.append({'start_s': start['timestamp_s'], 'end_s': previous['timestamp_s'],
                              'start_frame': start['source_frame_index_zero_based'],
                              'end_frame': previous['source_frame_index_zero_based'],
                              'duration_s': previous['timestamp_s']-start['timestamp_s'],
                              'scene_id': start['scene_id']})
    for row in rows:
        speed = row['features']['motion_p90_body_heights_s']
        good = speed is not None and speed <= threshold
        continuous = (previous is not None and row['scene_id'] == previous['scene_id']
                      and row['pitcher'] is not None and previous['pitcher'] is not None
                      and row['pitcher']['track_id'] == previous['pitcher']['track_id']
                      and 0 < row['timestamp_s']-previous['timestamp_s'] <= .15
                      and not row['scene_change_suspected'])
        if not good or (start is not None and not continuous):
            finish()
            start = None
        if good and start is None:
            start = row
        previous = row
    finish()
    return intervals


def rule_review(rows, context=None, enable_rule7=False, threshold=.08, min_pause=.15):
    """Return review candidates only, with explicit context and quality gates."""
    context = context or {}
    if not math.isfinite(threshold) or threshold < 0 or not math.isfinite(min_pause) or min_pause <= 0:
        raise ValueError('Motion threshold must be nonnegative and minimum duration positive')
    records = {k: {'rule': f'6.02(a)({k})', 'status': 'UNKNOWN', 'reasons': [], 'evidence': []}
               for k in ('1', '13', '7')}
    records['7']['status'] = 'DISABLED' if not enable_rule7 else 'UNKNOWN'
    pauses = pause_intervals(rows, threshold, min_pause)
    report = {'scope': ['6.02(a)(1)', '6.02(a)(13)'] + (['6.02(a)(7)'] if enable_rule7 else []),
              'context': context, 'low_motion_intervals': pauses, 'rules': records,
              'thresholds': {'low_motion_body_heights_s': threshold, 'min_measurable_pause_s': min_pause},
              'threshold_warning': 'Engineering thresholds, NOT rule-defined stop time; no final balk labels',
              'final_balk_decision': None, 'human_review_required': True}
    active = ['1', '13'] + (['7'] if enable_rule7 else [])
    if context.get('runner_present') is False or context.get('ball_in_play') is False:
        for key in active:
            records[key].update(status='NOT_APPLICABLE', reasons=['reviewer_context_no_runner_or_dead_ball'])
        return report
    required = ['runner_present', 'ball_in_play', 'original_speed_verified',
                'single_view_verified', 'pitcher_identity_verified']
    missing = [name for name in required if context.get(name) is not True]
    if missing:
        for key in active:
            records[key]['reasons'] = ['context_unverified: ' + ', '.join(missing)]
        return report
    start, end = context.get('analysis_start_s'), context.get('analysis_end_s')
    if (isinstance(start, bool) or isinstance(end, bool)
            or not isinstance(start, (float, int)) or not isinstance(end, (float, int))
            or not math.isfinite(start) or not math.isfinite(end) or not start < end):
        for key in active:
            records[key]['reasons'] = ['set_analysis_start_s_and_analysis_end_s']
        return report
    window = [r for r in rows if start <= r['timestamp_s'] <= end]
    if (len(window) < 4 or window[0]['timestamp_s']-start > .1 or end-window[-1]['timestamp_s'] > .1
            or len({r['scene_id'] for r in window}) != 1
            or any(r['scene_change_suspected'] for r in window)
            or len({r['pitcher']['track_id'] for r in window if r['pitcher']}) != 1
            or any(b['timestamp_s']-a['timestamp_s'] > .15 for a, b in zip(window, window[1:]))):
        for key in active:
            records[key]['reasons'] = ['insufficient_contiguous_single_view_window']
        return report
    valid = [r for r in window if r['features']['motion_p90_body_heights_s'] is not None]
    if len(valid)/len(window) < .9:
        for key in active:
            records[key]['reasons'] = ['pose_motion_coverage_below_90_percent']
        return report
    onset = context.get('pitching_motion_start_s')
    if isinstance(onset, bool) or not isinstance(onset, (int, float)) or not math.isfinite(onset) or not start < onset < end:
        for key in active:
            records[key]['reasons'] = ['review_and_set_pitching_motion_start_s']
        return report
    local_pauses = pause_intervals(window, threshold, min_pause)
    before = [p for p in local_pauses if p['end_s'] <= onset]
    after = [p for p in local_pauses if p['start_s'] > onset]
    if context.get('set_position') is False:
        records['13'].update(status='NOT_APPLICABLE', reasons=['reviewer_confirmed_not_set_position'])
    elif context.get('set_position') is True and context.get('delivery_completed') is True:
        records['13'].update(status='OBSERVATION_ONLY' if before else 'REVIEW_REQUIRED',
                             reasons=['low_motion_before_delivery_not_proof_of_complete_stop'] if before
                             else ['no_measurable_pause_before_delivery_not_automatic_balk'], evidence=before)
    else:
        records['13']['reasons'] = ['set_position_or_actual_delivery_unverified']
    if context.get('pivot_contact_at_motion_start') is True and context.get('pitching_motion_confirmed') is True:
        if after and context.get('delivery_completed') is False:
            records['1'].update(status='REVIEW_REQUIRED', reasons=['motion_then_pause_and_reviewed_no_delivery; check_exceptions'], evidence=after)
        else:
            records['1'].update(status='OBSERVATION_ONLY', reasons=['stop_or_delivery_outcome_not_established'], evidence=after)
    else:
        records['1']['reasons'] = ['pitching_motion_or_initial_rubber_contact_unverified']
    if enable_rule7:
        side = context.get('pivot_side')
        if (context.get('rubber_detection_reviewed') is not True or side not in ('left', 'right')
                or context.get('pitching_motion_confirmed') is not True):
            records['7']['reasons'] = ['rubber_detections_pivot_side_and_pitching_motion_require_review']
        else:
            motion_rows = [r for r in window if r['timestamp_s'] >= onset]
            quality = [r for r in motion_rows if r['foot_rubber']['quality_ok']
                       and r['foot_rubber'][side+'_gap_px'] is not None]
            if len(quality) / max(1, len(motion_rows)) < .9:
                records['7']['reasons'] = ['foot_or_rubber_visibility_below_90_percent']
            else:
                separated = [r for r in quality if r['foot_rubber'][side+'_gap_px'] > max(4, .015*(r['pitcher']['bbox'][3]-r['pitcher']['bbox'][1]))]
                records['7'].update(status='REVIEW_REQUIRED' if len(separated)/len(quality) >= .9 else 'OBSERVATION_ONLY',
                                     reasons=['2d_gap_only; bounding_boxes_do_not_establish_physical_contact'],
                                     evidence=[{'frame': r['source_frame_index_zero_based'],
                                                'timestamp_s': r['timestamp_s'],
                                                'gap_px': r['foot_rubber'][side+'_gap_px']} for r in separated])
    return report


def draw_observations(frame, row):
    import cv2
    out = frame.copy()
    for name, objects, color in [('ball', row['ball_detections'], (30, 210, 255)),
                                  ('rubber', row['rubber_detections'], (230, 160, 40))]:
        for obj in objects:
            a, b, c, d = map(int, obj['bbox'])
            cv2.rectangle(out, (a, b), (c, d), color, 2)
            cv2.putText(out, f"{name} {obj['confidence']:.2f}", (a, max(16, b-5)), cv2.FONT_HERSHEY_SIMPLEX, .5, color, 1)
    pitcher = row['pitcher']
    if pitcher:
        a, b, c, d = map(int, pitcher['bbox'])
        cv2.rectangle(out, (a, b), (c, d), (60, 230, 80), 2)
        cv2.putText(out, f"pitcher candidate / track {pitcher['track_id']}", (a, max(18, b-7)), cv2.FONT_HERSHEY_SIMPLEX, .5, (60, 230, 80), 1)
        pts = {p['name']: tuple(map(int, p['xy_pixels'])) for p in pitcher['keypoints'] if p['observed']}
        for a, b in EDGES:
            if a in pts and b in pts:
                cv2.line(out, pts[a], pts[b], (60, 230, 80), 2)
        for pt in pts.values():
            cv2.circle(out, pt, 3, (30, 60, 245), -1)
    else:
        cv2.putText(out, 'Pitcher UNKNOWN - no crowd pose fallback', (15, 55), cv2.FONT_HERSHEY_SIMPLEX, .6, (50, 90, 255), 2)
    cv2.putText(out, f"frame {row['source_frame_index_zero_based']} / {row.get('timestamp_s')}s / observations only", (15, 25), cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 255), 2)
    return out


def process_video(engine, video, destination, roi=None, stride=1, max_frames=None, reset_frames=()):
    import cv2
    if not isinstance(stride, int) or stride < 1:
        raise ValueError('stride must be a positive integer')
    if max_frames is not None and (not isinstance(max_frames, int) or max_frames < 1):
        raise ValueError('max_frames must be a positive integer or None')
    validate_roi(roi)
    video, destination = Path(video), Path(destination)
    destination.mkdir(parents=True, exist_ok=False)
    cap = cv2.VideoCapture(str(video))
    if not cap.isOpened():
        raise ValueError('Cannot decode video: ' + str(video))
    width, height = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = float(cap.get(cv2.CAP_PROP_FPS))
    if not math.isfinite(fps) or fps <= 0:
        cap.release()
        raise ValueError('Encoded FPS unavailable')
    temporary = destination / 'overlay_mpeg4.mp4'
    writer = cv2.VideoWriter(str(temporary), cv2.VideoWriter_fourcc(*'mp4v'), fps/stride, (width, height))
    if not writer.isOpened():
        cap.release()
        raise RuntimeError('Video encoder unavailable')
    engine.reset()
    rows, previous, stats, times = [], None, Counter(), []
    frame_index, last_timestamp, previous_pts = 0, -1.0, None
    truncated, pending_reset = False, False
    try:
        with (destination/'observations.jsonl').open('x', encoding='utf-8') as output:
            while True:
                ok, frame = cap.read()
                if not ok:
                    break
                index = frame_index
                frame_index += 1
                if index in reset_frames:
                    pending_reset = True
                if index % stride:
                    continue
                if max_frames is not None and len(rows) >= max_frames:
                    truncated = True
                    break
                pts = float(cap.get(cv2.CAP_PROP_POS_MSEC)) / 1000
                valid_pts = math.isfinite(pts) and pts >= 0 and (previous_pts is None or pts > previous_pts)
                # Preserve a monotonic source-time axis; record every fallback explicitly.
                timestamp = pts if valid_pts and pts > last_timestamp else max(index/fps, last_timestamp + stride/fps)
                time_basis = 'decoder_pts' if timestamp == pts and valid_pts else 'encoded_fps_fallback'
                if math.isfinite(pts):
                    previous_pts = pts
                last_timestamp = timestamp
                tick = time.perf_counter()
                row = engine.step(frame, index, timestamp, roi=roi, force_reset=pending_reset)
                pending_reset = False
                row['timestamp_basis'] = time_basis
                row['original_motion_speed_verified'] = False
                row['features'] = motion_features(previous, row)
                overlay = draw_observations(frame, row)
                writer.write(overlay)
                row['timing_ms']['frame_pipeline_before_json_write'] = 1000*(time.perf_counter()-tick)
                output.write(json.dumps(row, ensure_ascii=False, allow_nan=False)+'\n')
                if len(rows) < 3:
                    cv2.imwrite(str(destination/f'preview_{len(rows):03}.jpg'), overlay)
                rows.append(row)
                times.append(row['timing_ms'])
                previous = row
                stats['processed_frames'] += 1
                stats['pitcher_frames'] += row['pitcher'] is not None
                stats['ball_detected_frames'] += bool(row['ball_detections'])
                stats['rubber_detected_frames'] += bool(row['rubber_detections'])
                stats['rubber_quality_frames'] += row['foot_rubber']['quality_ok']
                stats['timestamp_fallback_frames'] += time_basis != 'decoder_pts'
                stats['scene_changes_suspected'] += row['scene_change_suspected']
                if len(rows) % 30 == 0:
                    output.flush()
                    print(video.name, dict(stats))
    finally:
        cap.release()
        writer.release()
    if not rows:
        raise ValueError('No frames processed')
    final = temporary
    ffmpeg = shutil.which('ffmpeg')
    if ffmpeg:
        candidate = destination/'overlay.mp4'
        conversion = subprocess.run([ffmpeg, '-hide_banner', '-loglevel', 'error', '-i', str(temporary),
                                     '-an', '-c:v', 'libx264', '-crf', '20', '-movflags', '+faststart',
                                     '-y', str(candidate)], capture_output=True, text=True, timeout=600)
        if conversion.returncode == 0:
            final = candidate
            temporary.unlink()
        else:
            print('H264 preview conversion failed; MPEG4 retained:', conversion.stderr[-500:])
    stable = times[5:] if len(times) > 10 else times
    timings = {k: {'median': float(np.median([t[k] for t in stable])),
                   'p95': float(np.quantile([t[k] for t in stable], .95))} for k in stable[0]}
    metadata = {'source_video': str(video), 'source_sha256': sha256_file(video),
                'width': width, 'height': height, 'encoded_fps': fps, 'stride': stride,
                'decoded_frames': frame_index, 'truncated_by_limit': truncated,
                'statistics': dict(stats), 'pose_keypoint_names': engine.keypoint_names,
                'configuration': asdict(engine.config), 'manual_pitcher_roi': roi,
                'manual_reset_frames': list(reset_frames), 'overlay_video': final.name,
                'overlay_note': 'Silent constant-FPS preview; use source timestamps and original video for review',
                'timing_ms': timings, 'timing_note': 'GPU synchronized; excludes capture/network/Qwen/umpire delivery latency',
                'model_files': {k: {'path': str(v), 'sha256': sha256_file(v)} for k, v in engine.paths.items()},
                'pose_checkpoint': str(engine.pose.onnx_model),
                'pose_checkpoint_sha256': sha256_file(engine.pose.onnx_model),
                'baseballcv_registry_commit': BASEBALLCV_COMMIT,
                'versions': {p: importlib.metadata.version(p) for p in ('ultralytics', 'rtmlib', 'onnxruntime-gpu', 'torch')},
                'limitations': ['no glove output', 'no runner recognition', 'no physical foot contact decision',
                                'no final balk classification', 'no pose fine-tuning or Qwen execution',
                                'scene-change heuristic is not guaranteed; review single-view segments']}
    write_json(destination/'metadata.json', metadata)
    write_json(destination/'rule_review.json', rule_review(rows))
    return rows, metadata
