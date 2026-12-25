import ast
import copy
import json
from pathlib import Path
import tempfile
import time
import types
import unittest
from test_glove_join import fixture, ROOT, M
import b07_rules as B
import b01_rules
import detect_rules as D
import explain

THRESHOLDS={'balk':.85,'suspect':.5}


def clip(n=100,starts=(20,),fps=30):
    rows=fixture(n=n,joined_at=n+1);features=[]
    for i,r in enumerate(rows):
        r['timestamp_s']=i/fps
        p={q['name']:q for q in r['pitcher']['keypoints']}
        # Replace fixture's separate movement at frame 40.
        for name,xy in dict(right_knee=[570,740],right_ankle=[570,900]).items():p[name]['xy_pixels']=xy
        for start in starts:
            if start<=i<start+30:
                rise=min(100,20+35*(i-start))
                p['right_knee']['xy_pixels']=[570,740-rise]
                p['right_ankle']['xy_pixels']=[570,900-rise]
                if i>=start+5:
                    p['right_wrist']['xy_pixels']=[770,280]
                    p['right_elbow']['xy_pixels']=[710,360]
        rb=dict(bbox=[200,910,350,930],confidence=.9)
        r['rubber_detections']=[rb];r['foot_rubber']=dict(quality_ok=True,rubber_candidate=rb)
        r['glove_detections']=[];r['ball_detections']=[]
        features.append(dict(frame=i,foot_contact=dict(left_gap_body_heights=.08,right_gap_body_heights=.12),ball_separation_candidate=[]))
    return rows,features


def run(rows,features):return B.evaluate(rows,features)


class B07RuleTests(unittest.TestCase):
    def test_real_measurement_function_feeds_independent_rule(self):
        rows,_=clip()
        measured=M.measure(rows,{'min_low_seconds':.2})
        result=D.summarize(rows,measured['features'],{'episodes':[]})
        self.assertEqual(result['b07']['state'],'MATCH')
        for r in rows[:24]:r['foot_rubber']['rubber_candidate']['bbox']=[410,910,510,935]
        measured=M.measure(rows,{'min_low_seconds':.2})
        self.assertEqual(run(rows,measured['features'])['state'],'NO_MATCH')

    def test_camera_translation_of_stationary_person_not_motion(self):
        rows,fs=clip(starts=())
        for i,r in enumerate(rows):
            for k in r['pitcher']['keypoints']:k['xy_pixels']=[k['xy_pixels'][0]+i*4,k['xy_pixels'][1]+i*2]
            b=r['pitcher']['bbox'];r['pitcher']['bbox']=[b[0]+i*4,b[1]+i*2,b[2]+i*4,b[3]+i*2]
        self.assertFalse(run(rows,fs)['rule_satisfied'])

    def test_rule_works_without_hand_episodes_or_ball_detections(self):
        rows,fs=clip();before=copy.deepcopy((rows,fs))
        d=D.summarize(rows,fs,{'episodes':[]},b01_config={'no_ball_enabled':False})
        self.assertEqual(d['b07']['state'],'MATCH')
        self.assertEqual(d['b07']['events'][0]['onset']['frame'],20)
        self.assertFalse(d['b07']['hand_join_required'])
        self.assertEqual(before,(rows,fs))
        json.dumps(d,allow_nan=False)

    def test_stationary_off_plate_is_not_balk(self):
        rows,fs=clip(starts=())
        r=run(rows,fs);self.assertEqual(r['state'],'UNKNOWN');self.assertFalse(r['rule_satisfied'])

    def test_supported_leg_lift_without_arm_action_is_initiation(self):
        rows,fs=clip()
        for r in rows:
            for p in r['pitcher']['keypoints']:
                if p['name']=='right_wrist':p['xy_pixels']=[850,500]
                if p['name']=='right_elbow':p['xy_pixels']=[650,420]
        result=run(rows,fs)
        self.assertTrue(result['rule_satisfied'])
        self.assertIsNone(result['events'][0]['arm'])

    def test_contact_at_start_then_off_in_followthrough_not_b07(self):
        rows,fs=clip()
        for f in fs[:24]:f['foot_contact']['left_gap_body_heights']=0
        r=run(rows,fs);self.assertEqual(r['state'],'NO_MATCH');self.assertEqual(r['motion_event_count'],1)

    def test_one_foot_on_plate_not_both_off(self):
        rows,fs=clip()
        for f in fs:f['foot_contact']['right_gap_body_heights']=0
        self.assertEqual(run(rows,fs)['state'],'NO_MATCH')

    def test_missing_plate_or_foot_does_not_become_non_contact(self):
        for kind in ('plate','one_gap','both_gaps','heel','confidence','nan','jump'):
            rows,fs=clip();i=19
            if kind=='plate':rows[i]['foot_rubber']={}
            elif kind=='one_gap':fs[i]['foot_contact']['left_gap_body_heights']=None
            elif kind=='both_gaps':fs[i]['foot_contact']={}
            elif kind=='heel':next(k for k in rows[i]['pitcher']['keypoints'] if k['name']=='left_heel')['observed']=False
            elif kind=='confidence':rows[i]['foot_rubber']['rubber_candidate']['confidence']=.1
            elif kind=='nan':fs[i]['foot_contact']['left_gap_body_heights']=float('nan')
            else:rows[i]['foot_rubber']['rubber_candidate']['bbox']=[600,910,750,930]
            r=run(rows,fs);self.assertEqual(r['state'],'UNKNOWN',kind);self.assertFalse(r['rule_satisfied'])

    def test_uncertain_margin_is_not_automatic_violation(self):
        rows,fs=clip()
        for f in fs:f['foot_contact']['left_gap_body_heights']=.02
        self.assertEqual(run(rows,fs)['state'],'UNKNOWN')

    def test_cut_track_gap_and_missing_pose_break_motion_evidence(self):
        for kind in ('scene','track','frame','time','pose','camera'):
            rows,fs=clip()
            for i in range(21,len(rows)):
                if kind=='scene':rows[i]['scene_id']=1
                elif kind=='track':rows[i]['pitcher']['track_id']=2
                elif kind=='frame':rows[i]['source_frame_index_zero_based']+=4;fs[i]['frame']+=4
                elif kind=='time':rows[i]['timestamp_s']+=2
                elif kind=='camera':rows[i]['camera_id']='other'
            if kind=='pose':rows[21]['pitcher']=None
            self.assertFalse(run(rows,fs)['rule_satisfied'],kind)

    def test_unknown_fps_uses_explicit_frame_window(self):
        rows,fs=clip()
        for r in rows:r['timestamp_s']=None
        r=run(rows,fs);self.assertEqual(r['state'],'MATCH')
        self.assertIsNone(r['events'][0]['onset']['time_s'])

    def test_detects_later_event_not_just_first_hand_episode(self):
        rows,fs=clip(n=150,starts=(20,90))
        for f in fs[:60]:f['foot_contact']['left_gap_body_heights']=0
        r=run(rows,fs);self.assertEqual(r['motion_event_count'],2)
        self.assertEqual([e['state'] for e in r['events']],['NO_MATCH','MATCH'])

    def test_30_and_60fps_confirm(self):
        for fps in (30,60):
            rows,fs=clip(fps=fps);self.assertTrue(run(rows,fs)['rule_satisfied'])

    def test_misaligned_or_empty_inputs(self):
        rows,fs=clip();fs[0]['frame']=99
        with self.assertRaises(ValueError):run(rows,fs)
        self.assertEqual(run([],[])['state'],'UNKNOWN')


class DecisionTests(unittest.TestCase):
    def setUp(self):
        self.match=run(*clip())

    def test_qwen_normal_overridden_but_score_not_fabricated(self):
        d=B.combine(.08,THRESHOLDS,'yes',self.match)
        self.assertEqual(d['tier'],'balk');self.assertEqual(d['qwen_tier'],'normal')
        self.assertTrue(d['rule_override']);self.assertEqual(d['decision_source'],'b07_rule')
        self.assertNotIn('p_balk',d)

    def test_no_runner_never_applies_b07(self):
        for p in (.08,.95):
            d=B.combine(p,THRESHOLDS,'no',self.match)
            self.assertEqual(d['tier'],'normal');self.assertFalse(d['rule_b07_applied'])

    def test_unknown_runner_does_not_enable_override(self):
        self.assertEqual(B.combine(.08,THRESHOLDS,'unknown',self.match)['tier'],'normal')

    def test_no_match_and_unknown_preserve_other_qwen_balks(self):
        for state in ('NO_MATCH','UNKNOWN'):
            for p,tier in ((.08,'normal'),(.6,'suspect'),(.95,'balk')):
                self.assertEqual(B.combine(p,THRESHOLDS,'yes',dict(state=state,rule_satisfied=False))['tier'],tier)

    def test_b07_explanation_without_any_hand_episode(self):
        rows,fs=clip();det=D.summarize(rows,fs,{'episodes':[]},b01_config={'no_ball_enabled':False})
        decision=B.combine(.08,THRESHOLDS,'yes',det['b07'])
        out=explain.build({'measurements':{'time_unit':'encoded_second'}},{i:i/30 for i in range(100)},'balk',{'runners':'yes'},det,decision)
        self.assertEqual([c['id'] for c in out['clauses']],['6.02(a)(7)'])
        self.assertTrue(any(m['kind']=='B07 근거' for m in out['markers']))

    def test_removed_legacy_off_anywhere_does_not_emit_b07(self):
        e=dict(hand_join_frame=0,main_action_candidate_frame=20,post_join_pre_action_low_motion=[])
        det=dict(ball_ratio=0,glove_ratio=0,rubber_ratio=1,pitcher_frames=100,rubber={'status':'두 발 모두 떨어짐','off_runs':[(3,5)]})
        out=explain.build({'measurements':{'phase_context':{'episodes':[e]}}},{},'balk',{'runners':'yes'},det)
        self.assertFalse(any(c['id']=='6.02(a)(7)' for c in out['clauses']))

    def test_actual_runner_result_pipeline_with_mocked_gpu_boundary(self):
        # Execute the actual Runner.run method; stub only IO/CV/model boundaries.
        tree=ast.parse((ROOT/'pipeline.py').read_text(encoding='utf-8'))
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='Runner')
        func=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='run')
        code=compile(ast.fix_missing_locations(ast.Module(body=[func],type_ignores=[])),'pipeline.py','exec')
        rows,fs=clip();det=D.summarize(rows,fs,{'episodes':[]},b01_config={'no_ball_enabled':False});saved={}
        m=dict(id='B_stop02',ready=True,measurements={},thresholds=THRESHOLDS,name='B',kind='qwen')
        model=types.SimpleNamespace(p_balk=lambda *a:.08)
        runner=types.SimpleNamespace(models=lambda:[m],holder=types.SimpleNamespace(get=lambda m:model))
        env=dict(time=time,DATA_CFG={'measurements':{}},prepare_video=lambda j:None,observe=lambda *a:None,
            measure=lambda *a:({'measurements':{}},{i:i/30 for i in range(100)},det),b07_rules=B,b01_rules=b01_rules,explain=explain,
            write_json=lambda p,d:saved.update({p.name:d}),qwen_objects=types.SimpleNamespace(VERSION='test'),
            Withheld=type('Withheld',(Exception,),{}),traceback=__import__('traceback'))
        exec(code,env)
        with tempfile.TemporaryDirectory() as tmp:
            for runners in ('yes','no'):
                job=types.SimpleNamespace(dir=Path(tmp),s={'options':{'model':'B_stop02','runners':runners,'source':'self'}})
                job.update=lambda **kw:job.s.update(kw)
                env['run'](runner,job)
                self.assertEqual(job.s['state'],'done',job.s)
                r=job.s['result'];self.assertEqual(r['p_balk'],.08)
                self.assertEqual(r['tier'],'balk' if runners=='yes' else 'normal')
                self.assertEqual(r['qwen_tier'],'normal')
                self.assertEqual(any(c['id']=='6.02(a)(7)' for c in r['clauses']),runners=='yes')
                self.assertEqual(saved['decision.json']['tier'],r['tier'])


if __name__=='__main__':unittest.main()
