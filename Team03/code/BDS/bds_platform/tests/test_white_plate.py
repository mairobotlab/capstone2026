import copy
import json
import sys
import types
import unittest

import cv2
import numpy as np
from test_glove_join import CODE, M
sys.path.insert(0,str(CODE/'cv'))
import cv_engine as E
import white_plate as P
import qwen_objects as O
import explain


def row(i=0):
    pts=dict(left_heel=[270,390],left_big_toe=[290,392],right_heel=[335,390],right_big_toe=[350,392],
             left_ankle=[278,383],right_ankle=[340,383])
    return dict(source_frame_index_zero_based=i,timestamp_s=i/30,scene_id=0,scene_change_suspected=False,
        pitcher=dict(bbox=[220,60,420,400],track_id=1,keypoints=[dict(name=k,xy_pixels=v,confidence=.9,observed=True) for k,v in pts.items()]),
        rubber_detections=[],ball_detections=[],glove_detections=[],foot_rubber={},timing_ms={'cv_total':1})


def frame(rectangle=(305,399,405,414),color=(245,245,245)):
    im=np.full((480,640,3),55,np.uint8)
    if rectangle is not None:cv2.rectangle(im,rectangle[:2],rectangle[2:],color,-1)
    return im


def process(det,im,r):return det.process(im,r,2,E.foot_rubber_evidence,E.CVConfig())


class WhitePlateTests(unittest.TestCase):
    def test_board_requires_five_stable_frames_and_uses_actual_foot_pipeline(self):
        detector=P.WhitePlate();im=frame()
        for i in range(4):
            out=process(detector,im,row(i));self.assertEqual(out['white_plate_observation']['status'],'pending')
            self.assertFalse(out.get('foot_rubber',{}).get('quality_ok',False))
        out=process(detector,im,row(4))
        self.assertTrue(out['foot_rubber']['quality_ok'])
        self.assertEqual(out['foot_rubber']['rubber_candidate']['detection_source'],P.SOURCE)
        self.assertFalse(out['white_plate_observation']['plate_identity_verified'])
        gap=M.foot_contact(out,M.DEFAULTS)
        self.assertIsNotNone(gap['left_gap_body_heights']);self.assertIsNotNone(gap['right_gap_body_heights'])

    def test_white_sneaker_excluded(self):
        im=frame((258,370,305,393))
        candidates,_=P.find_candidates(im,row())
        self.assertEqual(candidates,[])

    def test_long_chalk_line_and_white_shirt_excluded(self):
        for rect in ((120,408,500,411),(260,160,380,260)):
            self.assertEqual(P.find_candidates(frame(rect),row())[0],[])

    def test_colored_or_dark_board_not_white(self):
        for color in ((0,0,255),(100,100,100)):
            self.assertEqual(P.find_candidates(frame(color=color),row())[0],[])

    def test_ambiguous_boards_not_arbitrarily_chosen(self):
        im=frame((220,399,310,414));cv2.rectangle(im,(330,399),(420,414),(245,245,245),-1)
        detector=P.WhitePlate()
        for i in range(8):out=process(detector,im,row(i))
        self.assertEqual(out['white_plate_observation']['status'],'ambiguous')
        self.assertFalse(out['rubber_detections'])

    def test_cut_track_frame_gap_time_gap_reset_confirmation(self):
        for kind in ('scene','track','frame','time','unknown_track'):
            detector=P.WhitePlate()
            for i in range(4):process(detector,frame(),row(i))
            r=row(4)
            if kind=='scene':r['scene_id']=1
            elif kind=='track':r['pitcher']['track_id']=2
            elif kind=='frame':r['source_frame_index_zero_based']=10
            elif kind=='time':r['timestamp_s']=3
            else:r['pitcher']['track_id']=None
            out=process(detector,frame(),r)
            self.assertEqual(out['white_plate_observation']['status'],'pending')
            self.assertEqual(out['white_plate_observation']['stable_frames'],1)

    def test_board_disappears_no_held_contact_or_box(self):
        detector=P.WhitePlate()
        for i in range(5):process(detector,frame(),row(i))
        out=process(detector,frame(None),row(5))
        self.assertEqual(out['white_plate_observation']['status'],'not_observed')
        self.assertFalse(out['rubber_detections'])
        self.assertFalse(out['white_plate_observation']['held_coordinates_used'])

    def test_moving_object_does_not_accumulate_stable_count(self):
        detector=P.WhitePlate()
        for i in range(8):
            out=process(detector,frame((200+i*17,399,290+i*17,414)),row(i))
            self.assertNotEqual(out['white_plate_observation']['status'],'used')

    def test_existing_usable_baseballcv_candidate_is_preserved(self):
        r=row();rubber=dict(bbox=[300,398,400,415],confidence=.9,class_id=2)
        r['rubber_detections']=[rubber];r['foot_rubber']=E.foot_rubber_evidence(r['pitcher'],[rubber],E.CVConfig())
        original=copy.deepcopy(r['foot_rubber']);out=process(P.WhitePlate(),frame(),r)
        self.assertEqual(out['foot_rubber'],original)
        self.assertEqual(out['white_plate_observation']['status'],'baseballcv_candidate_used')

    def test_no_pitcher_and_disabled_mode_do_not_invent_plate(self):
        r=row();r['pitcher']=None
        out=process(P.WhitePlate(),frame(),r)
        self.assertFalse(out['rubber_detections'])
        r=row();before=copy.deepcopy(r)
        out=process(P.WhitePlate({'enabled':False}),frame(),r)
        self.assertEqual(out,before)

    def test_moderately_rotated_plate_detected(self):
        im=frame(None);quad=cv2.boxPoints(((355,407),(100,18),15)).astype(np.int32)
        cv2.fillConvexPoly(im,quad,(245,245,245))
        self.assertTrue(P.find_candidates(im,row())[0])

    def test_qwen_gets_assumption_and_distances_not_fake_model_confidence(self):
        detector=P.WhitePlate();rows=[process(detector,frame(),row(i)) for i in range(10)]
        measured=M.measure(rows);phase={'episodes':[{'join':4,'close_end':8,'posture':{'main_action_start':8}}]}
        packet=O.augment({'measurements':{},'images':[]},rows,measured,phase)
        obj=packet['measurements']['object_observations'];sample=obj['episodes'][0]['main_action_feet']
        self.assertEqual(sample['rubber_source'],P.SOURCE)
        self.assertTrue(sample['white_platform_assumed'])
        self.assertIsNone(sample['rubber_confidence'])
        self.assertIsNotNone(sample['rubber_geometry_score'])
        self.assertIsNotNone(sample['left_gap_body_heights'])
        self.assertIsNone(obj['coverage']['rubber']['confidence'])
        output=explain.build(packet,{},'normal',{})
        self.assertTrue(any('흰 발판을 투수판으로 사용' in s for s in output['detections']))
        json.dumps(packet,allow_nan=False)

    def test_cv_cache_fingerprint_tracks_white_config(self):
        hashes=[]
        for n in (5,7):
            worker=types.SimpleNamespace(process_one=lambda *args:args[-1])
            P.install_worker_cache(worker,{'confirm_frames':n})
            hashes.append(worker.process_one(None,None,None,None,None,'original'))
        self.assertNotEqual(hashes[0],hashes[1])


if __name__=='__main__':unittest.main()
