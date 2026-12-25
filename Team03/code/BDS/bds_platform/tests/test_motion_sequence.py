import ast
import copy
import json
from pathlib import Path
import tempfile
import types
import unittest
from test_glove_join import ROOT, CODE, fixture, M
from test_b07_rules import THRESHOLDS
import temporal_evidence as T
import input_views as V
import qwen_motion as Q
import qwen_b01
import b07_rules
import b01_rules
import explain


def setup(n=100):
    rows=fixture(n=n)
    features=[]
    for i,r in enumerate(rows):
        r['timestamp_s']=i/30
        speed=.2 if 25<=i<32 or 50<=i<85 else .001
        features.append(dict(frame=i,time_s=i/30,group_speed={g:speed for g in T.GROUPS},residual=.001,
            joint_speed={'right_wrist':1. if i==70 else .01},ball_separation_candidate=[]))
    measured=dict(features=features,time_unit='encoded_second',config=dict(low_motion_per_second=.03,min_low_seconds=.2,residual_limit=.002,lookback=3))
    phase={'episodes':[dict(join=10,join_transition_observed=True,left_censored=False,posture={'main_action_start':25})]}
    return rows,measured,phase


class SequenceTests(unittest.TestCase):
    def test_real_measure_child_rebuilds_packet_from_unchanged_observations(self):
        import cv2
        import numpy as np
        import subprocess,sys
        import qwen_objects,judge,qwen_train
        tree=ast.parse((ROOT/'pipeline.py').read_text(encoding='utf-8'))
        fn=next(x for x in tree.body if isinstance(x,ast.FunctionDef) and x.name=='measure')
        code=compile(ast.fix_missing_locations(ast.Module(body=[fn],type_ignores=[])),'pipeline.py','exec')
        with tempfile.TemporaryDirectory() as tmp:
            jobdir=Path(tmp);(jobdir/'data/media').mkdir(parents=True);(jobdir/'cv_cache/clip').mkdir(parents=True)
            rows=fixture(n=50);obs=jobdir/'cv_cache/clip/observations.jsonl'
            original='\n'.join(json.dumps(r) for r in rows);obs.write_text(original,encoding='utf-8')
            writer=cv2.VideoWriter(str(jobdir/'data/media/clip.mp4'),cv2.VideoWriter_fourcc(*'mp4v'),30,(1000,1000))
            for i in range(50):writer.write(np.full((1000,1000,3),120,np.uint8))
            writer.release()
            def write(p,data):p.write_text(json.dumps(data),encoding='utf-8')
            env=dict(ROOT=ROOT,json=json,sys=sys,subprocess=subprocess,code_copy=lambda *a:CODE,CFG={},
                detect_rules=__import__('detect_rules'),qwen_objects=qwen_objects,qwen_b01=qwen_b01,temporal_evidence=T,
                write_json=write,evidence_video=lambda *a:None)
            exec(code,env)
            job=types.SimpleNamespace(dir=jobdir,s={'options':{'runners':'yes','posture':'set'}},update=lambda **kw:None)
            model=json.loads((ROOT/'models/C3_key10_motion_sequence_v11/model.json').read_text(encoding='utf-8'))
            packet,_,det=env['measure'](job,model,model['measurements'])
            self.assertEqual(obs.read_text(encoding='utf-8'),original)
            self.assertGreater(packet['metadata']['additional_images'],0)
            self.assertEqual(len(V.records(packet,model['views'])),12+packet['metadata']['additional_images'])
            self.assertFalse(det['b01']['no_ball_policy']['enabled'])
            self.assertFalse((jobdir/'packets/clip/consecutive_tile.jpg').exists())
            j=object.__new__(judge.QwenJudge);j.Q=qwen_train;j._orig=qwen_train.prompt_text;j.m=model
            j.instruction=model['instruction'];j.rule_patch=judge.RULE_TEXT_PATCH[model['rule_text']];j.prompt_replace=model['prompt_replace']
            texts=[j._prompt(packet,query) for query in ('balk','b01','b13')]
            self.assertEqual(len(set(texts)),3)
            self.assertIn('motion_sequence_context',texts[0]);self.assertIn('B01과 B13을 모두 검토',texts[0])

    def test_first_motion_restop_and_later_delivery_are_all_visible(self):
        rows,m,p=setup();a=T.analyse(rows,m,p);frames=[x['frame'] for x in a['selected']]
        for frame in (10,25,32,49,50,70,99):self.assertIn(frame,frames)
        self.assertEqual(frames,sorted(set(frames)));self.assertEqual(len(frames),24)
        self.assertEqual(a['windows'][0]['end']['frame'],99)
        self.assertTrue(any(r['start']['frame']==32 and r['meets_experimental_duration'] for r in a['windows'][0]['low_motion_runs']))

    def test_moving_legs_do_not_count_as_simultaneous_stop(self):
        rows,m,p=setup()
        for f in m['features']:f['group_speed']={'torso':.001,'arms':.001,'legs':.2}
        self.assertEqual(T.analyse(rows,m,p)['windows'][0]['low_motion_runs'],[])

    def test_missing_joint_measurements_are_not_zero_or_bridged(self):
        rows,m,p=setup()
        for i in range(36,46):m['features'][i]['group_speed']['legs']=None
        w=T.analyse(rows,m,p)['windows'][0]
        self.assertGreaterEqual(w['invalid_motion_measurement_frames'],10)
        self.assertFalse(any(r['start']['frame']<=36 and r['end']['frame']>=45 for r in w['low_motion_runs']))

    def test_scene_cut_track_and_gap_are_separate_windows(self):
        for kind in ('scene','track','gap'):
            rows,m,p=setup();p['episodes'].append(dict(join=65,left_censored=True,posture={'main_action_start':75}))
            for i in range(60,100):
                if kind=='scene':rows[i]['scene_id']=1
                elif kind=='track':rows[i]['pitcher']['track_id']=2
                else:rows[i]['timestamp_s']+=1
            a=T.analyse(rows,m,p);self.assertEqual(len(a['windows']),2)
            self.assertLess(a['windows'][0]['end']['frame'],a['windows'][1]['start']['frame'])

    def test_rejoin_in_same_scene_does_not_drop_first_interruption(self):
        rows,m,p=setup();p['episodes'].append(dict(join=45,left_censored=False,posture={'main_action_start':50}))
        a=T.analyse(rows,m,p);self.assertEqual(len(a['windows']),1)
        self.assertIn(25,[x['frame'] for x in a['selected']]);self.assertIn(50,[x['frame'] for x in a['selected']])

    def test_no_join_and_left_censored_are_explicit(self):
        rows,m,p=setup();p['episodes'][0].update(join=0,left_censored=True,join_transition_observed=False)
        self.assertTrue(T.analyse(rows,m,p)['windows'][0]['left_censored'])
        a=T.analyse(rows,m,{'episodes':[]});self.assertEqual(a['selected'],[]);self.assertIn('no_window_reason',a)

    def test_longer_window_not_claimed_contiguous_and_budget_enforced(self):
        rows,m,p=setup(n=300);a=T.analyse(rows,m,p)
        self.assertEqual(len(a['selected']),24)
        self.assertFalse(a['windows'][0]['sampling_is_contiguous'])
        self.assertGreater(a['windows'][0]['max_sample_gap_s'],.2)

    def test_frame_time_mismatch_is_rejected(self):
        rows,m,p=setup();m['features'][0]['frame']=9
        with self.assertRaises(ValueError):T.analyse(rows,m,p)
        rows,m,p=setup();m['time_unit']='source_frame'
        with self.assertRaises(ValueError):T.analyse(rows,m,p)

    def test_real_video_extraction_fixed_crops_and_36_image_encoding(self):
        import cv2
        import numpy as np
        import torch
        from PIL import Image
        import qwen_train
        rows,m,p=setup()
        with tempfile.TemporaryDirectory() as tmp:
            job=Path(tmp);media=job/'data/media';media.mkdir(parents=True)
            writer=cv2.VideoWriter(str(media/'clip.mp4'),cv2.VideoWriter_fourcc(*'mp4v'),30,(1000,1000))
            self.assertTrue(writer.isOpened())
            for i in range(100):writer.write(np.full((1000,1000,3),i,np.uint8))
            writer.release()
            (job/'packets').mkdir();Image.new('RGB',(100,200)).save(job/'packets/base.jpg')
            packet=dict(id='clip',images=[dict(path='base.jpg',view=v,frame=i) for v,n in [('pitcher_crop',10),('feet_crop',1),('motion_graph',1)] for i in range(n)],measurements={},metadata={})
            old=copy.deepcopy(packet)
            out=T.augment(packet,rows,m,p,job,{'runners':'yes'})
            self.assertEqual(packet,old);self.assertEqual(len(out['images']),36)
            crops=out['images'][12:];self.assertEqual(len(set(tuple(x['crop']) for x in crops)),1)
            for x in crops:
                image=cv2.imread(str(job/'packets'/x['path']))
                self.assertLess(abs(float(image.mean())-x['frame']),5)
            class Processor:
                def apply_chat_template(self,msgs,**kw):return 'full' if len(msgs)>1 else 'prefix'
                def __call__(self,text,images,**kw):
                    self.n=len(images);ids=[1,2,3,4,5] if text==['full'] else [1,2,3]
                    return {'input_ids':torch.tensor([ids]),'attention_mask':torch.ones((1,len(ids)),dtype=torch.long),'image_grid_thw':torch.ones((len(images),3),dtype=torch.long)}
            q=types.SimpleNamespace(ClipCollator=qwen_train.ClipCollator,fit_image=qwen_train.fit_image,IMAGE_BUDGETS=qwen_train.IMAGE_BUDGETS,completion_mask=qwen_train.completion_mask,prompt_text=lambda p:'fixture',target_text=lambda r:'true')
            processor=Processor();views=V.KEY10+[T.VIEW]
            collator=V.subset_collator(q,views)(processor,[out],job/'packets',14000,36)
            collator.encode({'id':'clip'},True);self.assertEqual(processor.n,36)
            bad=copy.deepcopy(out);bad['images'].pop()
            with self.assertRaises(ValueError):V.records(bad,views)

    def test_joint_scores_never_use_max_or_erase_earlier_interruption(self):
        self.assertIn(' 뒤의 정지 하나가 앞서 발생한 동작 중단을 없애지는 않습니다',Q.GUIDANCE)
        for prob in (.1,.6,.9):
            result=Q.combine(prob,{'B01':.99,'B13':.99},THRESHOLDS,'yes',{})
            self.assertEqual(result['tier'],qwen_b01.tier(prob,THRESHOLDS))
        self.assertEqual(Q.combine(.99,{'B01':.99,'B13':.99},THRESHOLDS,'no',{})['tier'],'normal')
        self.assertTrue(Q.combine(.1,{'B01':None,'B13':None},THRESHOLDS,'yes',{'state':'MATCH','rule_satisfied':True})['rule_b07_applied'])

    def test_actual_runner_reuses_cache_and_both_clause_questions(self):
        import time
        tree=ast.parse((ROOT/'pipeline.py').read_text(encoding='utf-8'));cls=next(x for x in tree.body if isinstance(x,ast.ClassDef) and x.name=='Runner')
        fn=next(x for x in cls.body if isinstance(x,ast.FunctionDef) and x.name=='run')
        code=compile(ast.fix_missing_locations(ast.Module(body=[fn],type_ignores=[])),'pipeline.py','exec')
        from test_qwen_b01 import sample
        packet,det=sample();packet['measurements'].pop('qwen_b01_context');packet['measurements']['motion_sequence_context']={'windows':[]};packet['metadata']['additional_images']=0
        m=dict(id='sequence',ready=True,name='test',kind='qwen',motion_sequence=True,measurements={},thresholds=THRESHOLDS)
        for prob in (.1,.9):
            calls=[]
            def score(name,value):calls.append(name);return value
            judge=types.SimpleNamespace(p_balk=lambda *a:score('joint',prob),p_b01=lambda *a:score('B01',.95),p_b13=lambda *a:score('B13',.05))
            runner=types.SimpleNamespace(models=lambda:[m],holder=types.SimpleNamespace(get=lambda m:judge))
            def forbidden(*a):raise AssertionError('CV/prepare must not rerun')
            env=dict(time=time,DATA_CFG={'measurements':{}},prepare_video=forbidden,observe=forbidden,
                measure=lambda *a:(packet,{},det),cache_reuse=types.SimpleNamespace(verify=lambda *a:calls.append('verify')),
                b07_rules=b07_rules,b01_rules=b01_rules,qwen_b01=qwen_b01,qwen_motion=Q,explain=explain,
                write_json=lambda *a:None,qwen_objects=types.SimpleNamespace(VERSION='test'),Withheld=type('Withheld',(Exception,),{}),traceback=__import__('traceback'))
            exec(code,env)
            with tempfile.TemporaryDirectory() as tmp:
                job=types.SimpleNamespace(dir=Path(tmp),s=dict(options=dict(model='sequence',runners='yes'),reuse_observations=True,video={'frames':100}))
                job.update=lambda **kw:job.s.update(kw);env['run'](runner,job)
                self.assertEqual(job.s['state'],'done',job.s)
                self.assertEqual(calls,['verify','joint']+(['B01','B13'] if prob>.5 else []))
                self.assertEqual([c['id'] for c in job.s['result']['clauses']],['6.02(a)(1)'] if prob>.5 else [])


if __name__=='__main__':unittest.main()
