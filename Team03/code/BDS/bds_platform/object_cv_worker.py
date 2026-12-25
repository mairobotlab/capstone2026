"""Broadcast worker with the same hand-crop ball refinement as self mode."""
import argparse,json,sys
from pathlib import Path
ap=argparse.ArgumentParser();ap.add_argument('--config',required=True);ap.add_argument('--code',required=True)
a=ap.parse_args();sys.path.insert(0,str(Path(a.code)/'cv'))
import cv_engine as E
import cv_worker as W
from ball_roi import install, install_worker_cache
cfg=json.loads(Path(a.config).read_text(encoding='utf-8'))
install(E,cfg.get('ball_refinement'))
install_worker_cache(W,__file__,cfg.get('ball_refinement'))
W.PitcherCVEngine=E.PitcherCVEngine
W.run(a.config)
