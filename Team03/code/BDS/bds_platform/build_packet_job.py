"""별도 프로세스: 관측 결과로 C 입력 묶음(사진 13장 + 측정값)을 만든다. 글러브 손 모음 확장을 적용한다.

python build_packet_job.py --code <코드 폴더(A 또는 B 사본)> --job <작업 폴더> --measurements '<json>'
"""
import argparse, json, sys
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument('--code', required=True); ap.add_argument('--job', required=True); ap.add_argument('--measurements', required=True)
ap.add_argument('--views', default='null'); ap.add_argument('--phase', default='B')
a = ap.parse_args()
sys.path.insert(0, a.code)
import c_features
import phase_core
import glove_join
glove_join.install(c_features, phase_core)
import input_views
if a.phase == 'B_bridge': input_views.install_bridge(c_features, phase_core)
views = json.loads(a.views)
input_views.install_packet_builder(c_features, [v for v in views if v != 'motion_sequence'] if views else views)
build_packet = c_features.build_packet
from common import sha

job = Path(a.job); video = job / 'data' / 'media' / 'clip.mp4'
cfg = dict(measurements=json.loads(a.measurements), assets={'clip': sha(video)})
row = dict(id='clip', visual=dict(kind='video', path='media/clip.mp4'))
packet = build_packet(row, job / 'data', job / 'cv_cache' / 'clip' / 'observations.jsonl', job / 'packets', cfg)
print(json.dumps(dict(images=len(packet['images']),views=[r['view'] for r in packet['images']]), ensure_ascii=False))
