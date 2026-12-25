import copy
import json
import sys
import types
import unittest
from test_glove_join import fixture, measured, M, ROOT
import ball_roi as R
import ball_evidence as B


def sequence(xs):
    rows=fixture(n=len(xs),joined_at=0)
    for r,x in zip(rows,xs):
        r['ball_detections']=[] if x is None else [dict(bbox=[x-6,494,x+6,506],confidence=.9,class_id=0)]
    return rows


def evidence(rows):return B.enrich(rows,M.measure(rows,{'min_low_seconds':.2}))


class BallObservationTests(unittest.TestCase):
    def test_hand_then_continuous_ball_departure_is_candidate_not_throw_verdict(self):
        rows=sequence([600,610,770,900,1030]);original=copy.deepcopy(rows);m=evidence(rows)
        self.assertEqual(m['ball_sequence']['status'],'SEPARATION_CANDIDATE')
        self.assertFalse(m['ball_sequence']['possession_verified'])
        self.assertFalse(m['ball_sequence']['later_release_rules_out_prior_interruption'])
        self.assertEqual(m['ball_sequence']['pitch_or_pickoff_or_drop'],'UNKNOWN')
        self.assertEqual(rows,original)

    def test_no_detection_is_unknown_not_not_thrown(self):
        m=evidence(sequence([None]*8))
        self.assertEqual(m['ball_sequence']['status'],'UNKNOWN')
        self.assertFalse(m['ball_sequence']['missing_detection_means_not_thrown'])

    def test_one_near_frame_insufficient(self):
        self.assertEqual(evidence(sequence([600,770,900,1030]))['ball_sequence']['candidate_count'],0)

    def test_missing_ball_breaks_track(self):
        self.assertEqual(evidence(sequence([600,610,None,770,900]))['ball_sequence']['candidate_count'],0)

    def test_cut_or_identity_change_breaks_track(self):
        for key in ('scene','track'):
            rows=sequence([600,610,770,900,1030])
            for r in rows[2:]:
                if key=='scene':r['scene_id']=9
                else:r['pitcher']['track_id']=9
            self.assertEqual(evidence(rows)['ball_sequence']['candidate_count'],0)

    def test_stationary_false_positive_and_moving_hand_not_release(self):
        rows=sequence([600]*6)
        for i,r in enumerate(rows[2:]):
            next(k for k in r['pitcher']['keypoints'] if k['name']=='right_wrist')['xy_pixels']=[800+50*i,500]
        self.assertEqual(evidence(rows)['ball_sequence']['candidate_count'],0)

    def test_ball_far_from_hands_cannot_seed(self):
        self.assertEqual(evidence(sequence([900,910,920,930]))['ball_sequence']['candidate_count'],0)

    def test_no_timestamps_not_seconds(self):
        rows=sequence([600,610,770,900])
        for r in rows:r['timestamp_s']=None
        self.assertEqual(evidence(rows)['ball_sequence']['candidate_count'],0)

    def test_roi_is_bounded_and_cannot_run_without_pitcher(self):
        r=fixture()[0];regions=R.crops(r,1000,1000,R.DEFAULTS)
        self.assertLessEqual(len(regions),3)
        self.assertTrue(all(0<=a<c<=1000 and 0<=b<d<=1000 for a,b,c,d in [v['bbox'] for v in regions]))
        r['pitcher']=None;self.assertEqual(R.crops(r,1000,1000,R.DEFAULTS),[])

    def test_roi_coordinates_map_back_to_frame_and_nms_removes_duplicate(self):
        import numpy as np
        row=fixture()[0];region=R.crops(row,1000,1000,R.DEFAULTS)[0]['bbox']
        x,y=region[:2];target=[x+100,y+100,x+112,y+112]
        row['ball_detections']=[dict(bbox=target,confidence=.5,class_id=0)]
        calls=[]
        def predict(frame,**kw):
            calls.append(kw)
            return [[dict(bbox=[100,100,112,112],confidence=.9,class_id=0,track_id=None)]]
        engine=types.SimpleNamespace(objects=types.SimpleNamespace(predict=predict),ball_class=0,
            config=types.SimpleNamespace(device=0),unpack_detections=lambda r:r,synchronize=lambda:None)
        out=R.refine(engine,np.zeros((1000,1000,3),dtype=np.uint8),row,{'max_crops':1})
        self.assertEqual(len(out['ball_detections']),1)
        self.assertEqual(out['ball_detections'][0]['bbox'],target)
        self.assertEqual(out['ball_detections'][0]['detection_source'],'hand_roi')
        self.assertEqual(calls[0]['classes'],[0])
        self.assertEqual(calls[0]['imgsz'],640)
        self.assertFalse(out['ball_refinement']['hidden_ball_inferred'])

    def test_new_prompt_carries_unknown_and_prior_interruption_limits(self):
        from judge import QwenJudge
        q=types.SimpleNamespace(RULE_TEXT=M.RULE_TEXT)
        judge=QwenJudge.__new__(QwenJudge);judge.Q=q;judge.instruction='binary';judge.rule_patch=None
        judge._orig=lambda p:json.dumps(p['measurements'],ensure_ascii=False)
        p={'measurements':{'ball_sequence':evidence(sequence([None]*5))['ball_sequence']}}
        prompt=judge._prompt(p)
        self.assertTrue(prompt.startswith(B.GUIDANCE))
        self.assertIn('UNKNOWN',prompt)
        self.assertIn('그 전에 투구 관련 동작을 중단했는지는 별도로 판단',prompt)

    def test_cv_cache_fingerprint_changes_with_crop_settings(self):
        def fake(*args):return args[-1]
        outputs=[]
        for enabled in (True,False):
            worker=types.SimpleNamespace(process_one=fake)
            R.install_worker_cache(worker,__file__,{'enabled':enabled})
            outputs.append(worker.process_one(None,None,None,None,None,'base_source_hash'))
        self.assertNotEqual(outputs[0],outputs[1])

    def test_missing_release_alone_does_not_generate_B01_clause(self):
        import explain
        e=dict(hand_join_frame=0,set_ready_frame=0,main_action_candidate_frame=20,
            hand_separation_candidate_frame=20,knee_lift_candidate_frame=None,left_censored=False,
            post_join_pre_action_low_motion=[dict(start_frame=5,end_frame=15,frames=11,duration_encoded_s=.33)],
            post_join_motion_candidates=[])
        p={'measurements':{'time_unit':'encoded_second','phase_context':{'episodes':[e]}}}
        det=dict(ball_ratio=0,glove_ratio=1,rubber_ratio=0,pitcher_frames=50,
                 release_status='not_found',main_action_frame=20)
        out=explain.build(p,{i:i/30 for i in range(50)},'balk',{},det)
        self.assertFalse(any(c['id']=='6.02(a)(1)' for c in out['clauses']))
        self.assertTrue(any('확인 불가' in s for s in out['detections']))


if __name__=='__main__':unittest.main()
