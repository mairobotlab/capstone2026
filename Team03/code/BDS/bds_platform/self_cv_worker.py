"""직접 촬영 영상용 관측 (CV 가상환경에서 실행).

선배 cv_worker.py를 그대로 쓰되, 투수 찾기만 바꾼다.
- 원래: BaseballCV 투수 검출기(중계 화면용)가 'pitcher'로 잡은 사람
- 여기: 일반 사람 검출기(YOLO, COCO 'person')가 잡은 사람 중 화면에서 가장 큰 사람. 한 번 고르면 같은 추적 ID를 계속 따라감
RTMPose와 BaseballCV를 사용하며 손 주변 공 확대와 흰 발판 투수판 보완을 적용한다.

python self_cv_worker.py --config <cv_config.json> --code <BDS 코드 폴더> --person-weights <yolo 가중치 경로>
"""
import argparse, json, sys, types
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument('--config', required=True); ap.add_argument('--code', required=True); ap.add_argument('--person-weights', required=True)
a = ap.parse_args()
sys.path.insert(0, str(Path(a.code) / 'cv'))
import cv_engine as E
import cv_worker as W

MIN_CONF = 0.35


def select_largest(self, candidates, width, height, roi=None):
    eligible = [c for c in candidates if c['confidence'] >= MIN_CONF and c['track_id'] is not None]
    if self.track_id is not None:   # 이미 고른 사람을 계속 따라감 (원래 선택기와 같은 규칙)
        same = [c for c in eligible if c['track_id'] == self.track_id]
        if len(same) == 1 and E.box_iou(same[0]['bbox'], self.last_box) >= 0.05:
            self.last_box = same[0]['bbox']; self.lost = 0
            return same[0], 'locked_person_track'
        self.lost += 1
        if self.lost <= self.config.max_lost_frames: return None, 'person_track_lost'
        self.reset()
    if not eligible: return None, 'no_person'
    chosen = max(eligible, key=lambda c: (c['bbox'][2] - c['bbox'][0]) * (c['bbox'][3] - c['bbox'][1]))
    self.track_id, self.last_box = chosen['track_id'], chosen['bbox']
    return chosen, 'largest_person'


_orig_init = E.PitcherCVEngine.__init__
def patched_init(self, *args, **kwargs):
    _orig_init(self, *args, **kwargs)
    from ultralytics import YOLO
    w = Path(a.person_weights); w.parent.mkdir(parents=True, exist_ok=True)
    self.phc = YOLO(str(w))                       # 없으면 ultralytics가 이 경로로 내려받음 (인터넷 필요)
    self.pitcher_class = E.find_class(self.phc.names, {'person'})
    self.paths = {**self.paths, 'person': w}
    self.selector.select = types.MethodType(select_largest, self.selector)
    print('직접 촬영 모드: 사람 검출기', w.name, 'class', self.pitcher_class, flush=True)

E.PitcherCVEngine.__init__ = patched_init
from ball_roi import install, install_worker_cache
settings = json.loads(Path(a.config).read_text(encoding='utf-8'))
install(E, settings.get('ball_refinement'))
install_worker_cache(W, __file__, settings.get('ball_refinement'))
import white_plate
white_plate.install(E, settings.get('white_plate'))
white_plate.install_worker_cache(W, settings.get('white_plate'))
W.PitcherCVEngine = E.PitcherCVEngine
W.run(a.config)
