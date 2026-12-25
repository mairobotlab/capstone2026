import ast
import copy
import json
from pathlib import Path
import tempfile
import types
import unittest
from test_glove_join import ROOT,fixture
import cache_reuse as C


def seed(root):
    import cv2
    import numpy as np
    job=root/'old_job';(job/'data/media').mkdir(parents=True);(job/'cv_cache/clip').mkdir(parents=True);(job/'packets/clip').mkdir(parents=True)
    writer=cv2.VideoWriter(str(job/C.MEDIA),cv2.VideoWriter_fourcc(*'mp4v'),30,(64,64))
    for i in range(20):writer.write(np.full((64,64,3),i,np.uint8))
    writer.release()
    rows=fixture(n=20)
    for i,r in enumerate(rows):r.update(frame_width=64,frame_height=64,timestamp_s=i/30)
    (job/C.OBS).write_text('\n'.join(json.dumps(r) for r in rows),encoding='utf-8')
    C.write(job/'status.json',dict(id='old_job',state='done',filename='mlb015.mp4',options=dict(model='old',runners='yes',source='broadcast',posture='set',start=2,end=3)))
    C.write(job/'packets/clip/C_complete.json',dict(key=dict(source_signature=C.digest(job/C.MEDIA),observations_sha256=C.digest(job/C.OBS))))
    return job


class CacheTests(unittest.TestCase):
    def test_new_job_exact_copy_keeps_old_results_and_options(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);old=seed(root);before={p.relative_to(old):C.digest(p) for p in old.rglob('*') if p.is_file()}
            jid=C.create(root,'old_job','new_model');new=root/jid
            self.assertNotEqual(new,old);self.assertTrue(C.read(new/'status.json')['reuse_observations'])
            self.assertEqual(C.read(new/'status.json')['options']['start'],2)
            self.assertEqual(C.read(new/'status.json')['options']['model'],'new_model')
            self.assertFalse((new/'packets').exists());self.assertEqual(C.digest(new/C.OBS),C.digest(old/C.OBS))
            self.assertEqual(C.digest(new/C.MEDIA),C.digest(old/C.MEDIA));C.verify(new)
            self.assertEqual({p.relative_to(old):C.digest(p) for p in old.rglob('*') if p.is_file()},before)
            (new/C.OBS).write_text('changed',encoding='utf-8')
            with self.assertRaises(ValueError):C.verify(new)

    def test_corrupt_mismatched_or_active_source_rejected_without_job(self):
        for kind in ('hash','incomplete','active'):
            with tempfile.TemporaryDirectory() as tmp:
                root=Path(tmp);old=seed(root)
                if kind=='hash':(old/C.OBS).write_text((old/C.OBS).read_text(encoding='utf-8')+'\n',encoding='utf-8')
                elif kind=='active':
                    s=C.read(old/'status.json');s['state']='running';C.write(old/'status.json',s)
                else:
                    lines=(old/C.OBS).read_text(encoding='utf-8').splitlines()[:-1];(old/C.OBS).write_text('\n'.join(lines),encoding='utf-8')
                    r=C.read(old/'packets/clip/C_complete.json');r['key']['observations_sha256']=C.digest(old/C.OBS);C.write(old/'packets/clip/C_complete.json',r)
                with self.assertRaises(ValueError):C.create(root,'old_job','new')
                self.assertEqual(len(list(root.iterdir())),1)

    def test_path_traversal_rejected(self):
        for jid in ('../secret','a/b','..',r'a\b','C:/x'):
            with self.assertRaises(ValueError):C.child(Path('.'),jid)

    def test_actual_http_route_queues_same_server_worker(self):
        import re,urllib.parse
        tree=ast.parse((ROOT/'server.py').read_text(encoding='utf-8'));cls=next(x for x in tree.body if isinstance(x,ast.ClassDef) and x.name=='H')
        fn=next(x for x in cls.body if isinstance(x,ast.FunctionDef) and x.name=='do_POST')
        code=compile(ast.fix_missing_locations(ast.Module(body=[fn],type_ignores=[])),'server.py','exec')
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);seed(root);queued=[]
            env=dict(re=re,urllib=__import__('urllib'),RUNNER=types.SimpleNamespace(models=lambda:[dict(id='new',ready=True)],submit=queued.append),
                P=types.SimpleNamespace(CFG={'default_model':'new'},cache_reuse=C,JOBS=root))
            exec(code,env);replies=[]
            handler=types.SimpleNamespace(path='/api/jobs/old_job/reanalyze?model=new',send_json=lambda obj,code=200:replies.append((obj,code)))
            env['do_POST'](handler)
            self.assertEqual(replies[0][1],200);self.assertEqual(queued,[replies[0][0]['id']])
            self.assertFalse(replies[0][0]['cv_inference_repeated'])


if __name__=='__main__':unittest.main()
