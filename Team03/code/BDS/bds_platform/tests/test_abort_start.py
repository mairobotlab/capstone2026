import copy
import unittest
from test_b07_rules import clip, THRESHOLDS
import b07_rules as B
import b01_rules as A
import detect_rules as D
import explain


def aborted(contact=True):
    rows,fs=clip(n=100,starts=())
    for i,(r,f) in enumerate(zip(rows,fs)):
        pts={p['name']:p for p in r['pitcher']['keypoints']}
        rise=min(100,20+35*(i-20)) if 20<=i<32 else max(0,100-20*(i-31)) if i>=32 else 0
        for name,y in [('knee',740),('ankle',900),('heel',915),('big_toe',920)]:
            pts['right_'+name]['xy_pixels'][1]=y-rise
        if contact:
            f['foot_contact']['left_gap_body_heights']=0
            r['foot_rubber']['rubber_candidate']['bbox']=[410,910,510,935]
    return rows,fs


class AbortTests(unittest.TestCase):
    def test_b01_no_ball_and_no_join_still_matches_positive_return_evidence(self):
        rows,fs=aborted();prior=copy.deepcopy((rows,fs))
        det=D.summarize(rows,fs,{'episodes':[]},b01_config={'no_ball_enabled':False})
        self.assertTrue(det['b01']['rule_satisfied'],det['b01'])
        decision=B.combine(.08,THRESHOLDS,'yes',det['b07'],det['b01'])
        self.assertEqual(decision['tier'],'balk');self.assertTrue(decision['rule_b01_applied'])
        self.assertEqual(decision['qwen_tier'],'normal');self.assertFalse(decision['rule_b07_applied'])
        self.assertEqual(prior,(rows,fs))
        out=explain.build({'measurements':{'time_unit':'encoded_second'}},{i:i/30 for i in range(100)},'balk',{'runners':'yes'},det,decision)
        self.assertEqual([c['id'] for c in out['clauses']],['6.02(a)(1)'])

    def test_b07_lift_then_abort_without_arm_is_detected(self):
        rows,fs=aborted(False);det=D.summarize(rows,fs,{'episodes':[]},b01_config={'no_ball_enabled':False})
        self.assertTrue(det['b07']['rule_satisfied'])
        self.assertFalse(det['b01']['rule_satisfied'])
        self.assertIsNone(det['b07']['events'][0]['arm'])

    def test_pause_while_leg_raised_is_not_enough_for_b01(self):
        rows,fs=aborted();rows=rows[:31];fs=fs[:31]
        self.assertFalse(A.evaluate(rows,fs)['rule_satisfied'])

    def test_throwing_arm_action_with_invisible_ball_not_b01(self):
        rows,fs=aborted()
        for i in range(25,40):
            q=next(p for p in rows[i]['pitcher']['keypoints'] if p['name']=='right_wrist')
            q['xy_pixels'][1]-=min(150,30*(i-24))
        self.assertFalse(A.evaluate(rows,fs)['rule_satisfied'])

    def test_stationary_or_small_foot_adjustment_not_positive(self):
        for mode in ('still','small','support_moves'):
            rows,fs=aborted()
            for i in range(20,38):
                p={q['name']:q for q in rows[i]['pitcher']['keypoints']}
                if mode=='still':p['right_knee']['xy_pixels'][1]=740;p['right_ankle']['xy_pixels'][1]=900
                elif mode=='small':p['right_knee']['xy_pixels'][1]=710;p['right_ankle']['xy_pixels'][1]=875
                else:p['left_ankle']['xy_pixels'][0]+=100
            self.assertFalse(B.evaluate(rows,fs)['rule_satisfied'])
            self.assertFalse(A.evaluate(rows,fs)['rule_satisfied'])

    def test_pose_gap_or_throw_evidence_blocks_abort(self):
        for mode in ('wrist','scene','time','ball','support','plate','jump'):
            rows,fs=aborted()
            if mode=='wrist':next(q for q in rows[28]['pitcher']['keypoints'] if q['name']=='right_wrist')['observed']=False
            elif mode=='scene':rows[28]['scene_id']=99
            elif mode=='time':rows[28]['timestamp_s']+=.5
            elif mode=='ball':fs[28]['ball_separation_candidate']=[{'later_frame':30}]
            elif mode=='support':next(q for q in rows[28]['pitcher']['keypoints'] if q['name']=='left_ankle')['xy_pixels'][0]+=40
            elif mode=='plate':rows[28]['foot_rubber']={}
            else:next(q for q in rows[28]['pitcher']['keypoints'] if q['name']=='right_knee')['xy_pixels'][0]+=100
            self.assertFalse(A.evaluate(rows,fs)['rule_satisfied'],mode)

    def test_later_ball_does_not_erase_completed_abort(self):
        rows,fs=aborted();fs[70]['ball_separation_candidate']=[{'later_frame':73}]
        self.assertTrue(A.evaluate(rows,fs)['rule_satisfied'])

    def test_absent_plate_gives_pose_candidate_not_automatic_b01(self):
        rows,fs=aborted()
        for r in rows:r['foot_rubber']={}
        result=A.evaluate(rows,fs)
        self.assertFalse(result['rule_satisfied'])
        self.assertTrue(result['events'][0]['pose_abort_observed'])

    def test_no_runner_gate_for_both_rules(self):
        for contact in (True,False):
            rows,fs=aborted(contact);d=D.summarize(rows,fs,{'episodes':[]},b01_config={'no_ball_enabled':False})
            for p in (.08,.99):
                decision=B.combine(p,THRESHOLDS,'no',d['b07'],d['b01'])
                self.assertEqual(decision['tier'],'normal');self.assertEqual(decision['applied_rules'],[])

if __name__=='__main__':unittest.main()
