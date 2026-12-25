"""Regressions: separated hands, bright ground, sub-second twitch."""
import copy
import os
import unittest
import cv2
import numpy as np
from test_glove_join import fixture, measured, G, M, P
from test_white_plate import row, frame, process
import white_plate as W

SENSITIVE = dict(lookback=3, low_motion_per_second=.03, residual_limit=.002, min_low_seconds=.2, hands_gap=.045)


class StrictHandsTests(unittest.TestCase):
    def test_detached_hands_in_supplied_photo_geometry_are_open(self):
        # Manually estimated image coordinates, not an RTMPose inference test.
        rows=fixture(n=12)
        for r in rows:
            r['pitcher']['bbox']=[85,60,400,1225]
            for k in r['pitcher']['keypoints']:
                if k['name']=='left_wrist':k['xy_pixels']=[237,684]
                if k['name']=='right_wrist':k['xy_pixels']=[331,635]
            r['glove_detections']=[dict(bbox=[309,625,402,787],confidence=.9)]
        m=measured(rows)
        self.assertTrue(all(f['hand_gap']<.12 for f in m['features']))
        self.assertTrue(all(f['hand_join']['state']=='OPEN' for f in m['features']))
        self.assertEqual(G.hand_episodes(rows,m,P.DEFAULTS,P.blocks),[])

    def test_visible_glove_gap_overrides_close_wrist_distance(self):
        rows=fixture(n=20,joined_at=0)
        for r in rows:
            # glove wrist at the right edge; free wrist 30px away from glove
            for k in r['pitcher']['keypoints']:
                if k['name']=='left_wrist':k['xy_pixels']=[575,500]
                if k['name']=='right_wrist':k['xy_pixels']=[610,500]
        m=measured(rows)
        self.assertTrue(all(f['hand_gap']<.045 for f in m['features']))
        self.assertFalse(any(f['hand_join']['state']=='CLOSE' for f in m['features']))

    def test_glove_size_caps_margin(self):
        rows=fixture(n=12,joined_at=0)
        for r in rows:
            r['glove_detections'][0]['bbox']=[430,480,450,520]
            for k in r['pitcher']['keypoints']:
                if k['name']=='right_wrist':k['xy_pixels']=[462,500]
        m=measured(rows)
        self.assertFalse(any(f['hand_join']['state']=='CLOSE' for f in m['features']))

    def test_separated_wrists_without_glove_do_not_start_episode(self):
        rows=fixture(n=12)
        for r in rows:
            r['glove_detections']=[]
            next(k for k in r['pitcher']['keypoints'] if k['name']=='right_wrist')['xy_pixels']=[540,500]
        m=measured(rows)
        self.assertTrue(all(f['hand_join']['state']=='OPEN' for f in m['features']))


class SensitiveStopTests(unittest.TestCase):
    def test_small_out_and_back_twitch_breaks_previously_continuous_stop(self):
        for fps in (30,60):
            rows=fixture(n=40,joined_at=0)
            for i,r in enumerate(rows):r['timestamp_s']=i/fps
            next(k for k in rows[20]['pitcher']['keypoints'] if k['name']=='right_wrist')['xy_pixels'][0]+=4
            before=M.measure(rows,{'min_low_seconds':.2});after=M.measure(rows,SENSITIVE)
            self.assertTrue(any(r['start']<20<r['end'] for r in before['low_motion_runs']))
            self.assertFalse(any(r['start']<=20<=r['end'] for r in after['low_motion_runs']))
            self.assertTrue(after['low_motion_runs'])
            self.assertTrue(all(r['duration_encoded_s']>=.2 for r in after['low_motion_runs']))

    def test_small_tracking_jitter_not_zero_filled_and_static_still_detected(self):
        for jitter in (0,.3):
            rows=fixture(n=40,joined_at=0)
            for i,r in enumerate(rows):
                next(k for k in r['pitcher']['keypoints'] if k['name']=='right_wrist')['xy_pixels'][0]+=jitter*((i%5)-2)
            m=M.measure(rows,SENSITIVE)
            self.assertTrue(any(r['start']<=10 and r['end']>=30 for r in m['low_motion_runs']))
            self.assertEqual(m['config']['min_low_seconds'],.2)


class BrightGroundTests(unittest.TestCase):
    def test_white_board_on_bright_ground_is_not_merged_into_ground(self):
        im=np.full((480,640,3),185,np.uint8)
        cv2.rectangle(im,(305,399),(405,414),(245,245,245),-1)
        cs,_=W.find_candidates(im,row())
        self.assertEqual(len(cs),1)
        self.assertGreater(W._iou(cs[0]['bbox'],[305,399,406,415]),.9)
        d=W.WhitePlate()
        for i in range(5):out=process(d,im,row(i))
        self.assertEqual(out['white_plate_observation']['status'],'used')

    def test_bright_floor_without_board_stays_unknown(self):
        for brightness in (170,190,220,250):
            im=np.full((480,640,3),brightness,np.uint8)
            self.assertEqual(W.find_candidates(im,row())[0],[])

    @unittest.skipUnless(os.environ.get('BDS_WHITE_PLATE_TEST_IMAGE'),'optional user screenshot')
    def test_user_screenshot_with_manual_person_and_foot_coordinates(self):
        im=cv2.imdecode(np.fromfile(os.environ['BDS_WHITE_PLATE_TEST_IMAGE'],dtype=np.uint8),1)
        self.assertIsNotNone(im)
        r=row();r['pitcher']['bbox']=[85,60,400,1225]
        pts=dict(left_heel=[125,1180],left_big_toe=[258,1210],left_ankle=[155,1138],right_heel=[208,1110],right_big_toe=[350,1138],right_ankle=[233,1085])
        r['pitcher']['keypoints']=[dict(name=n,xy_pixels=v,observed=True,confidence=.9) for n,v in pts.items()]
        cs,_=W.find_candidates(im,r)
        self.assertEqual(len(cs),1)
        self.assertGreater(W._iou(cs[0]['bbox'],[4,1185,301,1288]),.5)


if __name__=='__main__':unittest.main()
