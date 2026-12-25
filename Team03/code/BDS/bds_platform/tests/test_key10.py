import ast
import copy
import json
from pathlib import Path
import tempfile
import subprocess
import sys
import types
import unittest
from unittest.mock import patch
from test_glove_join import ROOT, CODE, fixture
import input_views as V
import judge


class Key10Tests(unittest.TestCase):
    def test_real_packet_child_process_glove_bridge_and_key10(self):
        import cv2
        import numpy as np
        with tempfile.TemporaryDirectory() as tmp:
            job=Path(tmp);media=job/'data/media';media.mkdir(parents=True)
            obs=job/'cv_cache/clip/observations.jsonl';obs.parent.mkdir(parents=True)
            rs=fixture(n=50);obs.write_text('\n'.join(json.dumps(r) for r in rs),encoding='utf-8')
            video=cv2.VideoWriter(str(media/'clip.mp4'),cv2.VideoWriter_fourcc(*'mp4v'),30,(1000,1000))
            self.assertTrue(video.isOpened())
            try:
                for i in range(50):video.write(np.full((1000,1000,3),150,np.uint8))
            finally:video.release()
            result=subprocess.run([sys.executable,str(ROOT/'build_packet_job.py'),'--code',str(CODE),'--job',str(job),'--phase','B_bridge','--views',json.dumps(V.KEY10),'--measurements',json.dumps({'min_low_seconds':.2})],capture_output=True,text=True,encoding='utf-8',timeout=60)
            self.assertEqual(result.returncode,0,result.stderr)
            packet=json.loads((job/'packets/clip/packet.json').read_text(encoding='utf-8'))
            self.assertEqual(len(packet['images']),12)
            self.assertIn('hand_join_evidence',packet['measurements'])
            self.assertIn('ball_sequence',packet['measurements'])
            self.assertFalse((job/'packets/clip/consecutive_tile.jpg').exists())

    def test_input_filter_excludes_tile_but_keeps_feet_and_graph(self):
        p={'images':[{'view':'pitcher_crop','frame':i} for i in range(10)]+[{'view':v} for v in ('feet_crop','motion_graph','consecutive_tile')]}
        old=copy.deepcopy(p);r=V.records(p,V.KEY10)
        self.assertEqual(len(r),12);self.assertEqual(p,old)
        self.assertNotIn('consecutive_tile',[x['view'] for x in r])
        p['images'].pop(0)
        with self.assertRaises(ValueError):V.records(p,V.KEY10)

    def test_actual_c_packet_builder_skips_tile_function_and_outputs_12(self):
        # Real measurements, selection, frame decoding, cropping, graph and
        # packet serialization. Generated image fixture, no model inference.
        import c_features as F
        import glove_join
        import phase_core
        import cv2
        import numpy as np
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);obs=root/'observations.jsonl';rs=fixture(n=50)
            frames=[]
            for i in range(50):
                path=root/f'{i}.jpg';cv2.imwrite(str(path),np.full((1000,1000,3),150,np.uint8))
                frames.append({'image':path.name,'source_frame_index':i+1})
                rs[i]['source_image']=path.name
            obs.write_text('\n'.join(json.dumps(x) for x in rs),encoding='utf-8')
            # Restrict monkey patches to isolated namespace copies.
            f=types.SimpleNamespace(**F.__dict__)
            f.tile_window=lambda *args:(_ for _ in ()).throw(AssertionError('Tile must not be constructed'))
            V.install_packet_builder(f,V.KEY10)
            row={'id':'clip','visual':{'kind':'image_sequence','frames':frames}}
            packet=f.build_packet(row,root,obs,root/'out',{'measurements':{'min_low_seconds':.2},'assets':{'clip':'fixture'}})
            self.assertEqual(len(packet['images']),12)
            self.assertFalse((root/'out/clip/consecutive_tile.jpg').exists())
            self.assertIsNone(packet['metadata']['tile_center_source_frame'])
            self.assertEqual(f.build_packet(row,root,obs,root/'out',{'measurements':{'min_low_seconds':.2},'assets':{'clip':'fixture'}}),packet)

    def test_collator_passes_exactly_12_images_to_processor(self):
        import torch
        from PIL import Image
        import qwen_train as Q
        class Processor:
            def apply_chat_template(self,messages,**kwargs):return 'full' if len(messages)>1 else 'prefix'
            def __call__(self,text,images,**kwargs):
                self.count=len(images)
                ids=[1,2,3,4,5] if text==['full'] else [1,2,3]
                return {'input_ids':torch.tensor([ids]),'attention_mask':torch.ones((1,len(ids)),dtype=torch.long),'image_grid_thw':torch.ones((len(images),3),dtype=torch.long)}
        q=types.SimpleNamespace(ClipCollator=Q.ClipCollator,fit_image=Q.fit_image,IMAGE_BUDGETS=Q.IMAGE_BUDGETS,completion_mask=Q.completion_mask,prompt_text=lambda p:'fixture',target_text=lambda r:'true')
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);Image.new('RGB',(100,100)).save(root/'image.jpg')
            images=[{'view':view,'path':'image.jpg','frame':i} for view,n in V.COUNT.items() for i in range(n)]
            p={'id':'clip','images':images};processor=Processor()
            c=V.subset_collator(q,V.KEY10)(processor,[p],root,14000,13)
            batch=c.encode({'id':'clip'},True)
            self.assertEqual(processor.count,12);self.assertEqual(len(batch['image_grid_thw']),12)
            self.assertEqual(c.last_input_audit['image_count'],12)
            self.assertNotIn('consecutive_tile',c.last_input_audit['views'])

    def test_bridge_does_not_merge_visible_separation_or_fill_measurements(self):
        rs=fixture(n=20);eps=[dict(block=0,join=0,close_end=5,end_reason='wrists_missing',episode_end=5,separation=None),dict(block=0,join=9,close_end=19,end_reason='block_end',episode_end=19,separation=None)]
        for visible in (False,True):
            feats=[dict(hand_gap=.05,hand_join={'state':'CLOSE'},group_speed={'arms':0.}) for _ in rs]
            for i in range(6,9):feats[i]=dict(hand_gap=.2 if visible else None,hand_join={'state':'OPEN' if visible else 'UNKNOWN'},group_speed={'arms':None})
            measured={'time_unit':'encoded_second','features':feats};old=copy.deepcopy(measured)
            p=types.SimpleNamespace(hand_episodes=lambda *a:eps);f=types.SimpleNamespace(code_hash=lambda:'fixture')
            V.install_bridge(f,p);out=p.hand_episodes(rs,measured,{})
            self.assertEqual(len(out),2 if visible else 1);self.assertEqual(measured,old)

    def test_key10_prompt_removes_tile_instructions_and_preserves_objects(self):
        import qwen_train as Q
        manifest=ROOT/'models/C3_key10_b01_evidence_v10/model.json'
        m=json.loads(manifest.read_text(encoding='utf-8'))
        j=object.__new__(judge.QwenJudge);j.Q=Q;j._orig=Q.prompt_text
        j.instruction=m['instruction'];j.rule_patch=judge.RULE_TEXT_PATCH[m['rule_text']];j.prompt_replace=m['prompt_replace']
        packet={'measurements':{},'metadata':{}}
        text=j._prompt(packet)
        self.assertNotIn('16프레임',text);self.assertNotIn('타일은',text)
        self.assertIn('움직임 그래프',text)

if __name__=='__main__':unittest.main()
