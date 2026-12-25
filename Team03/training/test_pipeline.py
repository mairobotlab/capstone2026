"""CPU contract tests. These are not accuracy or GPU-memory benchmarks."""
from pathlib import Path
import copy,json,tempfile,unittest
import numpy as np
from PIL import Image
from common import read,write,lines,sha
from measurements import measure,DEFAULTS
from phase_core import analyse,new_measurements
from c_features import build_packet,tile_window,preview
from qwen_train import ClipCollator,fit_image,IMAGE_BUDGETS,completion_mask,metrics

def sequence(n=55):
    result=[]
    for i in range(n):
        points={'left_shoulder':[70,40],'right_shoulder':[130,40],'left_elbow':[70,70],'right_elbow':[130,70],
            'left_wrist':[70,80],'right_wrist':[130,80],'left_hip':[70,110],'right_hip':[130,110],
            'left_knee':[70,145],'right_knee':[130,145],'left_ankle':[70,180],'right_ankle':[130,180]}
        if 15<=i<35:points['left_wrist']=[95,80];points['right_wrist']=[105,80]
        if i>=35:points['left_knee'][1]-=30;points['left_wrist']=[40+i,110];points['right_wrist']=[160+i,80]
        result.append(dict(source_frame_index_zero_based=i,timestamp_s=None,scene_id=0,scene_change_suspected=False,
            pitcher=dict(bbox=[0,0,200,200],track_id=1,keypoints=[dict(name=k,xy_pixels=v,confidence=.99,observed=True) for k,v in points.items()]),
            ball_detections=[],foot_rubber={},source_image=f'frames/{i:03}.jpg',frame_width=220,frame_height=220))
    return result

class FakeProcessor:
    def apply_chat_template(self,msgs,tokenize=False,add_generation_prompt=False):
        return 'prefix'+(msgs[-1]['content'][0]['text'] if msgs[-1]['role']=='assistant' else '')
    def __call__(self,text,images,**kwargs):
        import torch
        self.last_sizes=[im.size for im in images]
        return dict(input_ids=torch.tensor([[ord(c) for c in text[0]]]),image_grid_thw=torch.tensor([[1,8,8]]*len(images)))

class Tests(unittest.TestCase):
    def test_sign_pause_not_legal_set_stop_and_missing_is_unknown(self):
        obs=sequence();m=measure(obs);phase=analyse(obs,m)
        self.assertTrue(any(r['start']<15 for r in m['low_motion_runs']))
        self.assertTrue(all(r['start']>=21 for r in phase['gated_low_motion_runs']))
        numbers=new_measurements(obs,m,phase,[(10,'sign'),(28,'set')])
        self.assertFalse(numbers['anchors'][0]['low_motion_candidate'])
        self.assertTrue(numbers['anchors'][1]['low_motion_candidate'])
        self.assertEqual(numbers['time_unit'],'source_frame')
        for r in obs[12:18]:r['pitcher']['keypoints']=[p for p in r['pitcher']['keypoints'] if not p['name'].endswith('wrist')]
        self.assertTrue(analyse(obs)['episodes'][0]['left_censored'])

    def test_tile_never_crosses_scene_or_repeats_sparse_frames(self):
        obs=sequence()
        for r in obs[30:]:r['scene_id']=1
        m=measure(obs);phase=analyse(obs,m);indices,_,_=tile_window(obs,m,phase)
        self.assertEqual(len(indices),16);self.assertEqual(indices,list(range(indices[0],indices[0]+16)))
        self.assertEqual(len({obs[i]['scene_id'] for i in indices}),1)
        with self.assertRaises(ValueError):tile_window(sequence(10),measure(sequence(10)),analyse(sequence(10)))

    def test_full_packet_collator_caching_and_no_label_input(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);obs=sequence();(root/'frames').mkdir()
            for i in range(len(obs)):
                im=Image.new('RGB',(220,220),(i*4,80,180));im.save(root/f'frames/{i:03}.jpg')
            lines(root/'obs.jsonl',obs)
            row=dict(id='sample',visual=dict(kind='image_sequence',frames=[]))
            cfg=dict(assets={'sample':'fixture'},measurements=DEFAULTS)
            pk=build_packet(row,root,root/'obs.jsonl',root/'packets',cfg)
            self.assertEqual(len(pk['images']),13)
            self.assertEqual(pk['images'][-1]['source_frames'],list(range(pk['images'][-1]['source_frames'][0],pk['images'][-1]['source_frames'][0]+16)))
            self.assertEqual(pk,build_packet(row,root,root/'obs.jsonl',root/'packets',cfg))
            with self.assertRaises(ValueError):build_packet(dict(row,binary_target='BALK'),root,root/'obs.jsonl',root/'packets',cfg)
            processor=FakeProcessor();collator=ClipCollator(processor,[pk],root/'packets')
            target=dict(id='sample',binary_target='NOT_BALK',supervised_eligible=True,domain='MLB_USER_NORMAL')
            encoded=collator.encode(target,True)
            self.assertTrue((encoded['labels'][0,:6]==-100).all())
            self.assertEqual(len(processor.last_sizes),13)
            self.assertGreater(np.prod(processor.last_sizes[-1]),np.prod(processor.last_sizes[0]))
            with self.assertRaises(ValueError):ClipCollator(processor,[pk],root/'packets',max_images=11).encode(target)
            preview(root/'packets',[pk]);self.assertTrue((root/'packets/index.html').is_file())
            (root/'packets/sample/motion_graph.png').write_bytes(b'corrupt')
            with self.assertRaises(ValueError):build_packet(row,root,root/'obs.jsonl',root/'packets',cfg)

    def test_pixel_budgets_and_invalid_output_penalty(self):
        for view,budget in IMAGE_BUDGETS.items():
            image=fit_image(Image.new('RGB',(800,1040)),budget)
            self.assertLessEqual(image.width*image.height,budget)
        result=metrics([dict(id='a',binary_target='BALK'),dict(id='b',binary_target='NOT_BALK')],
                       [dict(id='a',prediction=None),dict(id='b',prediction=False)])
        self.assertEqual(result['accuracy'],.5);self.assertEqual(result['recall'],0)
        with self.assertRaises(ValueError):completion_mask([1,2],[1,3,4])

if __name__=='__main__':unittest.main()
