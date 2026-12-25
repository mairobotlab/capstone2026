import ast
import copy
import json
from pathlib import Path
import tempfile
import time
import types
import unittest
from test_b07_rules import clip, THRESHOLDS, ROOT
import b01_rules
import b07_rules as B
import detect_rules as D
import no_ball_b01 as N
import explain


def policy(rows,features,phase=None,config=None):
    b07=B.evaluate(rows,features)
    return N.apply(rows,phase or {'episodes':[]},b07,b01_rules.evaluate(rows,features,b07),config)


class NoBallPolicyTests(unittest.TestCase):
    def test_pitch_motion_no_ball_overrides_normal_without_return(self):
        rows,fs=clip();before=copy.deepcopy((rows,fs));d=D.summarize(rows,fs,{'episodes':[]})
        self.assertTrue(d['b01']['no_ball_policy']['matched'])
        self.assertFalse(d['b01']['pose_rule_satisfied'])
        r=B.combine(.05,THRESHOLDS,'yes',d['b07'],d['b01'])
        self.assertEqual(r['tier'],'balk');self.assertEqual(r['qwen_tier'],'normal')
        self.assertTrue(r['b01_no_ball_policy_applied']);self.assertEqual(before,(rows,fs))
        json.dumps(d,allow_nan=False)

    def test_one_valid_ball_after_start_suppresses_policy_even_without_release(self):
        rows,fs=clip();rows[50]['ball_detections']=[dict(bbox=[10,10,15,15],confidence=.9)]
        result=policy(rows,fs)
        self.assertFalse(result['no_ball_policy']['matched'])
        self.assertEqual(result['no_ball_policy']['events'][0]['ball_frames'],1)

    def test_ball_before_start_or_outside_window_does_not_count(self):
        for i in (5,95):
            rows,fs=clip();rows[i]['ball_detections']=[dict(bbox=[10,10,15,15],confidence=.9)]
            self.assertTrue(policy(rows,fs)['no_ball_policy']['matched'])

    def test_low_confidence_or_invalid_box_not_counted(self):
        for d in (dict(bbox=[10,10,15,15],confidence=.1),dict(bbox=[10,10,10,15],confidence=.9)):
            rows,fs=clip();rows[50]['ball_detections']=[d]
            self.assertTrue(policy(rows,fs)['no_ball_policy']['matched'])

    def test_short_tail_uses_available_frames(self):
        rows,fs=clip(n=40);p=policy(rows,fs)['no_ball_policy']
        self.assertTrue(p['matched']);self.assertFalse(p['events'][0]['window_complete'])
        self.assertLess(p['events'][0]['observed_window_s'],2.)

    def test_missing_pitch_start_not_positive(self):
        self.assertFalse(policy(*clip(starts=()))['no_ball_policy']['matched'])

    def test_phase_start_alone_works_without_independent_lift(self):
        rows,fs=clip(starts=())
        p=policy(rows,fs,{'episodes':[{'posture':{'main_action_start':20}}]})
        self.assertTrue(p['no_ball_policy']['matched'])

    def test_cut_missing_pitcher_or_time_not_zero_ball_evidence(self):
        for mode in ('scene','pitcher','time','frame'):
            rows,fs=clip()
            if mode=='scene':rows[30]['scene_id']=1
            elif mode=='pitcher':rows[30]['pitcher']=None
            elif mode=='time':rows[30]['timestamp_s']=None
            else:rows[30]['source_frame_index_zero_based']=999;fs[30]['frame']=999
            self.assertFalse(policy(rows,fs)['no_ball_policy']['matched'],mode)

    def test_disable_and_no_runner_gate(self):
        rows,fs=clip();r=policy(rows,fs,config={'no_ball_enabled':False})
        self.assertEqual(r['no_ball_policy']['state'],'DISABLED');self.assertFalse(r['rule_satisfied'])
        r=policy(rows,fs)
        self.assertEqual(B.combine(.05,THRESHOLDS,'no',B.evaluate(rows,fs),r)['tier'],'normal')

    def test_explanation_labels_policy_not_observed_abort(self):
        rows,fs=clip();d=D.summarize(rows,fs,{'episodes':[]});r=B.combine(.05,THRESHOLDS,'yes',d['b07'],d['b01'])
        ex=explain.build({'measurements':{'time_unit':'encoded_second'}},{i:i/30 for i in range(100)},'balk',{'runners':'yes'},d,r)
        c=next(c for c in ex['clauses'] if c['id']=='6.02(a)(1)')
        self.assertEqual(c['source'],'user_no_ball_policy');self.assertIn('공 검출 0회',c['basis'])
        self.assertTrue(any('정상 투구도' in s for s in ex['notes']))

    def test_actual_runner_preserves_score_and_records_policy(self):
        tree=ast.parse((ROOT/'pipeline.py').read_text(encoding='utf-8'))
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='Runner')
        f=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='run')
        code=compile(ast.fix_missing_locations(ast.Module(body=[f],type_ignores=[])),'pipeline.py','exec')
        rows,fs=clip();det=D.summarize(rows,fs,{'episodes':[]});saved={}
        m=dict(id='C3_key10_motion_v7',ready=True,measurements={},thresholds=THRESHOLDS,name='C3',kind='qwen')
        runner=types.SimpleNamespace(models=lambda:[m],holder=types.SimpleNamespace(get=lambda m:types.SimpleNamespace(p_balk=lambda *a:.05)))
        env=dict(time=time,DATA_CFG={'measurements':{}},prepare_video=lambda j:None,observe=lambda *a:None,
            measure=lambda *a:({'measurements':{}},{i:i/30 for i in range(100)},det),b07_rules=B,b01_rules=b01_rules,explain=explain,
            write_json=lambda p,d:saved.update({p.name:d}),qwen_objects=types.SimpleNamespace(VERSION='test'),
            Withheld=type('Withheld',(Exception,),{}),traceback=__import__('traceback'))
        exec(code,env)
        with tempfile.TemporaryDirectory() as tmp:
            job=types.SimpleNamespace(dir=Path(tmp),s={'options':{'model':m['id'],'runners':'yes','source':'self'}})
            job.update=lambda **kw:job.s.update(kw)
            env['run'](runner,job)
            self.assertEqual(job.s['state'],'done',job.s)
            self.assertEqual(job.s['result']['p_balk'],.05)
            self.assertTrue(job.s['result']['b01_no_ball_policy_applied'])
            self.assertEqual(saved['decision.json']['b01_policy_version'],N.VERSION)
            self.assertTrue(any(c['id']=='6.02(a)(1)' for c in job.s['result']['clauses']))

if __name__=='__main__':unittest.main()
