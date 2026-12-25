import ast
import copy
import json
from pathlib import Path
import tempfile
import time
import types
import unittest
from test_b07_rules import clip, ROOT, THRESHOLDS
import b01_rules
import b07_rules as B
import detect_rules as D
import qwen_b01 as Q01
import judge
import explain


def sample():
    rows,fs=clip()
    for f in fs:f['foot_contact']['left_gap_body_heights']=0
    d=D.summarize(rows,fs,{'episodes':[]})
    packet=Q01.augment({'id':'clip','images':[],'measurements':{}},d,{'runners':'yes','posture':'set'})
    return packet,d


class QwenB01Tests(unittest.TestCase):
    def test_context_has_measurements_no_detector_verdicts(self):
        packet,det=sample()
        self.assertTrue(det['b01']['no_ball_policy']['matched'])
        context=packet['measurements']['qwen_b01_context']
        self.assertNotIn('windows',context)
        self.assertTrue(context['motion_candidates'])
        self.assertEqual(context['motion_candidates'][0]['onset'],det['b01']['events'][0]['onset'])
        def walk(obj):
            if isinstance(obj,dict):
                self.assertFalse(set(obj)&{'state','matched','rule_satisfied','reason','balk'})
                for v in obj.values():walk(v)
            elif isinstance(obj,list):
                for v in obj:walk(v)
        walk(context)
        self.assertNotIn('MATCH',json.dumps(context))

    def test_main_query_has_no_suffix_and_clause_query_is_neutral(self):
        p,_=sample();all_text=Q01.prompt_suffix(p);one=Q01.prompt_suffix(p,True)
        self.assertEqual(all_text,'');self.assertNotIn('사용자 지정',one)
        self.assertIn('이것만으로 B01=true를 선택하지 마세요',one)
        self.assertIn('정상적인 투구 후 멈춤만으로 중단을 단정하지 마세요',one)
        self.assertIn('B01(6.02(a)(1)) 해당 여부만',one)

    def test_model_can_reject_b01_despite_policy_match(self):
        _,d=sample();r=Q01.combine(.05,.05,THRESHOLDS,'yes',d['b07'])
        self.assertEqual(r['tier'],'normal')
        self.assertFalse(r['rule_b01_applied']);self.assertFalse(r['b01_no_ball_policy_applied'])

    def test_high_b01_cannot_raise_overall_normal(self):
        _,d=sample();r=Q01.combine(.05,.95,THRESHOLDS,'yes',d['b07'])
        self.assertEqual(r['tier'],'normal');self.assertEqual(r['decision_source'],'qwen')
        self.assertEqual(r['qwen_binary_tier'],'normal');self.assertFalse(r['rule_override'])
        self.assertFalse(r['qwen_b01_applied'])

    def test_secondary_score_never_changes_tier_across_thresholds(self):
        _,d=sample()
        for p in (0,.499,.5,.849,.85,1):
            for p01 in (None,0,.49,.5,.84,.85,1):
                r=Q01.combine(p,p01,THRESHOLDS,'yes',d['b07'])
                self.assertEqual(r['tier'],Q01.tier(p,THRESHOLDS))
                self.assertEqual(r['qwen_b01_applied'],p>=.5 and p01 is not None and p01>=.85)

    def test_low_b01_does_not_erase_primary_balk(self):
        _,d=sample();r=Q01.combine(.95,.05,THRESHOLDS,'yes',d['b07'])
        self.assertEqual(r['tier'],'balk');self.assertFalse(r['qwen_b01_applied'])

    def test_query_skipped_when_overall_normal_or_runners_not_yes(self):
        self.assertFalse(Q01.should_query(.05,THRESHOLDS,'yes'))
        self.assertFalse(Q01.should_query(.95,THRESHOLDS,'no'))
        self.assertFalse(Q01.should_query(.95,THRESHOLDS,'unknown'))
        self.assertTrue(Q01.should_query(.5,THRESHOLDS,'yes'))

    def test_return_observations_are_preserved_without_rule_label(self):
        from test_abort_start import aborted
        rows,fs=aborted()
        det=D.summarize(rows,fs,{'episodes':[]},b01_config={'no_ball_enabled':False})
        packet=Q01.augment({'measurements':{}},det,{'runners':'yes'})
        candidate=packet['measurements']['qwen_b01_context']['motion_candidates'][0]
        self.assertIsNotNone(candidate['return_start'])
        self.assertEqual(candidate['return_end'],det['b01']['events'][0]['return_end'])
        self.assertNotIn('rule_satisfied',json.dumps(candidate))

    def test_real_base_prompt_is_unchanged_by_b01_context(self):
        import qwen_train as Q
        m=json.loads((ROOT/'models/C3_key10_b01_evidence_v10/model.json').read_text(encoding='utf-8'))
        j=object.__new__(judge.QwenJudge);j.Q=Q;j._orig=Q.prompt_text;j.m=m
        j.instruction=m['instruction'];j.rule_patch=judge.RULE_TEXT_PATCH[m['rule_text']];j.prompt_replace=m['prompt_replace']
        packet,_=sample();clean=Q01.base_packet(packet)
        actual=j._prompt(packet)
        j.m={};expected=j._prompt(clean)
        self.assertEqual(actual,expected)
        self.assertNotIn('qwen_b01_context',actual)
        self.assertNotIn('공 객체 검출이 0회이면',actual)

    def test_actual_measure_disables_no_ball_policy_even_when_old_config_enables_it(self):
        from test_glove_join import M
        tree=ast.parse((ROOT/'pipeline.py').read_text(encoding='utf-8'))
        f=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='measure')
        code=compile(ast.fix_missing_locations(ast.Module(body=[f],type_ignores=[])),'pipeline.py','exec')
        rows,_=clip()
        for r in rows:r['foot_rubber']['rubber_candidate']['bbox']=[410,910,510,935]
        measured=M.measure(rows,{'min_low_seconds':.2})
        phase={'episodes':[],'gated_low_motion_runs':[],'config':{'close_gap':.045}}
        legacy=D.summarize(rows,measured['features'],phase,b01_config={'no_ball_enabled':True})
        self.assertTrue(legacy['b01']['no_ball_policy']['matched'])
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);folder=root/'packets/clip';folder.mkdir(parents=True)
            cache=root/'cv_cache/clip';cache.mkdir(parents=True)
            for name,data in (('measurements_full.json',measured),('phase_analysis.json',phase),('packet.json',{'id':'clip','images':[],'measurements':{}})):
                (folder/name).write_text(json.dumps(data),encoding='utf-8')
            (cache/'observations.jsonl').write_text('\n'.join(json.dumps(x) for x in rows),encoding='utf-8')
            env=dict(ROOT=ROOT,json=json,sys=__import__('sys'),code_copy=lambda *a:ROOT,
                subprocess=types.SimpleNamespace(run=lambda *a,**kw:types.SimpleNamespace(returncode=0)),
                CFG={'b01_rules':{'no_ball_enabled':True}},detect_rules=D,qwen_b01=Q01,
                write_json=lambda *a:None,evidence_video=lambda *a:None)
            exec(code,env)
            job=types.SimpleNamespace(dir=root,s={'options':{'runners':'yes'}},update=lambda **kw:None)
            for mode in ({},{'b01_decision':'qwen'}):
                _,_,det=env['measure'](job,mode,{})
                self.assertFalse(det['b01']['no_ball_policy']['enabled'])
                self.assertFalse(det['b01']['rule_satisfied'])

    def test_b07_and_runner_gates_still_work(self):
        yes={'state':'MATCH','rule_satisfied':True}
        self.assertTrue(Q01.combine(.05,.05,THRESHOLDS,'yes',yes)['rule_b07_applied'])
        self.assertEqual(Q01.combine(.95,.95,THRESHOLDS,'no',yes)['tier'],'normal')

    def test_b01_score_does_not_turn_on_unrelated_b13_candidate(self):
        packet,d=sample();packet['measurements']['phase_context']={'episodes':[dict(hand_join_frame=0,set_ready_frame=0,main_action_candidate_frame=20,posture_candidate='SET')]}
        decision=Q01.combine(.05,.95,THRESHOLDS,'yes',d['b07'])
        out=explain.build(packet,{i:i/30 for i in range(100)},decision['tier'],{'runners':'yes'},d,decision)
        self.assertEqual(out['clauses'],[])

    def test_actual_runner_and_explanation_use_qwen_not_old_policy(self):
        tree=ast.parse((ROOT/'pipeline.py').read_text(encoding='utf-8'))
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='Runner')
        f=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='run')
        code=compile(ast.fix_missing_locations(ast.Module(body=[f],type_ignores=[])),'pipeline.py','exec')
        packet,det=sample();saved={}
        m=dict(id='C3_key10_b01_evidence_v10',ready=True,measurements={},thresholds=THRESHOLDS,name='Qwen B01',kind='qwen',b01_decision='qwen')
        for score,score01,expected in ((.05,.95,'normal'),(.6,.95,'suspect'),(.95,.95,'balk'),(.95,.05,'balk')):
            calls=[]
            def b01_query(*args): calls.append('b01');return score01
            model=types.SimpleNamespace(p_balk=lambda *a:score,p_b01=b01_query)
            runner=types.SimpleNamespace(models=lambda:[m],holder=types.SimpleNamespace(get=lambda m:model))
            env=dict(time=time,DATA_CFG={'measurements':{}},prepare_video=lambda j:None,observe=lambda *a:None,
                measure=lambda *a:(packet,{i:i/30 for i in range(100)},det),b07_rules=B,b01_rules=b01_rules,qwen_b01=Q01,explain=explain,
                write_json=lambda p,d:saved.update({p.name:d}),qwen_objects=types.SimpleNamespace(VERSION='test'),
                Withheld=type('Withheld',(Exception,),{}),traceback=__import__('traceback'))
            exec(code,env)
            with tempfile.TemporaryDirectory() as tmp:
                job=types.SimpleNamespace(dir=Path(tmp),s={'options':{'model':m['id'],'runners':'yes','source':'self'}})
                job.update=lambda **kw:job.s.update(kw)
                env['run'](runner,job)
                self.assertEqual(job.s['state'],'done',job.s)
                r=job.s['result'];self.assertEqual(r['tier'],expected);self.assertEqual(r['p_balk'],score)
                self.assertEqual(bool(calls),score>=.5)
                self.assertEqual(r['p_b01'],score01 if score>=.5 else None)
                self.assertFalse(r['rule_b01_applied']);self.assertFalse(r['b01_no_ball_policy_applied'])
                clauses=[c for c in r['clauses'] if c['id']=='6.02(a)(1)']
                self.assertEqual(bool(clauses),score>=.5 and score01>=.85)
                if clauses:self.assertEqual(clauses[0]['source'],'qwen_b01_score')
                self.assertIn('qwen_b01_decision.json',saved)

    def test_real_score_path_runs_separate_prompts_and_audits_cpu_stub(self):
        # Real scoring/orchestration code; logits are a deterministic CPU stub,
        # not Qwen inference or a prediction-quality test.
        import torch
        class Tensor:
            def __init__(self,v):self.v=torch.tensor(v)
            def __getitem__(self,k):
                z=object.__new__(Tensor);z.v=self.v[k];return z
            def tolist(self):return self.v.tolist()
            def to(self,device):return self.v
        class Collator:
            def __init__(self,*args):self.last_input_audit={'image_count':12}
            def encode(self,row,training):
                captured.append(q.prompt_text(packet))
                return {'input_ids':Tensor([[1,2,3,8,4]]),'attention_mask':Tensor([[1,1,1,1,1]]),'labels':Tensor([[-100,-100,-100,8,4]]),'image_grid_thw':Tensor([[1,1,1]]*12)}
        def forward(**batch):
            logits=torch.zeros((1,1,10));logits[0,0,8]=1
            return types.SimpleNamespace(logits=logits)
        captured=[];packet,_=sample();packet['images']=[{'view':'pitcher_crop','frame':i} for i in range(10)]+[{'view':'feet_crop'},{'view':'motion_graph'}]
        q=types.SimpleNamespace(RULE_TEXT='original',prompt_text=lambda p:judge.OLD_INSTRUCTION+json.dumps(p['measurements']),target_text=lambda r:'original target',ClipCollator=Collator,clear_rope=lambda m:None)
        original=q.prompt_text
        j=object.__new__(judge.QwenJudge);j.Q=q;j._orig=original;j.m={'id':'test','b01_decision':'qwen'}
        j.instruction='full';j.rule_patch=None;j.prompt_replace=[];j.settings={'max_tokens':14000};j.views=None
        j.true_ids={8};j.false_ids={9};j.model=forward;j.processor=object()
        with tempfile.TemporaryDirectory() as tmp:
            cache=Path(tmp)/'packets';cache.mkdir()
            p=j.p_balk(packet,cache);p01=j.p_b01(packet,cache)
            self.assertAlmostEqual(p,p01);self.assertEqual(len(captured),2)
            self.assertNotEqual(captured[0],captured[1]);self.assertIs(q.prompt_text,original)
            expected=original(Q01.base_packet(packet)).replace(judge.OLD_INSTRUCTION,judge.INSTRUCTIONS['full'])
            self.assertEqual(captured[0],expected)
            self.assertNotIn('qwen_b01_context',captured[0])
            self.assertIn('qwen_b01_context',packet['measurements'])
            for prefix,query in (('qwen','balk'),('qwen_b01','b01')):
                self.assertTrue((Path(tmp)/(prefix+'_prompt.txt')).exists())
                audit=json.loads((Path(tmp)/(prefix+'_input_audit.json')).read_text(encoding='utf-8'))
                self.assertEqual(audit['query'],query);self.assertEqual(audit['image_count'],12)

if __name__=='__main__':unittest.main()
