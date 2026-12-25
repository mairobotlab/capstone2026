"""Originals -> verified all-frame CV cache -> C-format packets. Re-runnable after interruption."""
from pathlib import Path
import argparse,shutil,subprocess,sys
from common import HERE,read,rows,sha,write,lines,identity,unpack,verify_data
from cv_environment import worker_python,worker_env

def init(archive,work):
    root=unpack(archive,work);tr,va,cfg=verify_data(root,full=False)
    print(cfg['summary'],flush=True)
    print('Data ready:',root,flush=True)

def cv_code_hash():
    import hashlib
    return hashlib.sha256(b''.join((HERE/'cv'/n).read_bytes() for n in ['cv_worker.py','cv_engine.py','measurements.py'])).hexdigest()

def valid_observation(path,sid,cfg):
    path=Path(path);receipt=path.parent/'complete.json'
    if not receipt.is_file():return False
    try:
        r=read(receipt);k=r['key'];rel=sid+'/observations.jsonl'
        return (k['source_signature']==cfg['assets'][sid] and k['code_fingerprint']==cfg['expected_cv_code_hash']
            and k['cv_config']==cfg['cv_config'] and k['models']==cfg['expected_detector_hashes']
            and sha(path)==r['outputs'][rel])
    except (KeyError,OSError,ValueError):return False

def observation_file(work,sid,cfg):
    p=work/'observations'/sid/'observations.jsonl';receipt=p.parent/'reuse_receipt.json'
    if p.is_file() and receipt.is_file():
        r=read(receipt)
        if r['source_signature']!=cfg['assets'][sid] or r['observations_sha256']!=sha(p):raise ValueError('Observation cache changed '+sid)
        if r['cv_config']!=cfg['cv_config'] or r['cv_code_hash']!=cfg['expected_cv_code_hash'] or r['models']!=cfg['expected_detector_hashes']:raise ValueError('CV configuration changed '+sid)
        return p
    return None

def import_observation(source,work,sid,cfg):
    if not valid_observation(source,sid,cfg):return False
    p=work/'observations'/sid/'observations.jsonl';p.parent.mkdir(parents=True,exist_ok=True)
    tmp=p.with_suffix('.partial');shutil.copy2(source,tmp);tmp.replace(p)
    old=read(Path(source).parent/'complete.json')
    write(p.parent/'reuse_receipt.json',dict(source_signature=cfg['assets'][sid],observations_sha256=sha(p),
        original_path=str(source),cv_config=old['key']['cv_config'],cv_code_hash=old['key']['code_fingerprint'],models=old['key']['models']))
    return True

def validate_packets(work,selected,allow_missing=False):
    from c_features import code_hash,FEATURE_VERSION
    root=work/'packets';packets=[];cfg=read(work/'data/metadata/config.json')
    for r in selected:
        p=root/r['id']/'packet.json';receipt=p.parent/'C_complete.json'
        if not receipt.exists():
            if allow_missing:continue
            raise FileNotFoundError('C inputs not ready: '+r['id'])
        data=read(receipt);key=data['key']
        if key['source_signature']!=cfg['assets'][r['id']] or key['feature_code_hash']!=code_hash() or key['version']!=FEATURE_VERSION:raise ValueError('Stale C packet: '+r['id'])
        if key['measurement_config']!=cfg['measurements']:raise ValueError('Measurement settings changed')
        for rel,h in data['outputs'].items():
            if sha(root/rel)!=h:raise ValueError('Corrupt packet asset: '+rel)
        pk=read(p)
        if pk['id']!=r['id'] or len(pk['images'])!=13:raise ValueError('Expected 13 images per sample')
        if [x['view'] for x in pk['images']].count('motion_graph')!=1 or [x['view'] for x in pk['images']].count('consecutive_tile')!=1:raise ValueError('Missing graph/tile')
        packets.append(pk)
    return packets

def observe(work,smoke,reuse_roots):
    from c_features import build_packet,preview
    work=work.resolve();root=work/'data';tr,va,cfg=verify_data(root,full=False)
    if cv_code_hash()!=cfg['expected_cv_code_hash']:raise ValueError('Frozen observation engine changed')
    selected=tr+va
    if smoke:
        selected=[next(r for r in tr if r['domain']=='AIHUB_STAGED'),next(r for r in tr if r['domain']=='MLB_HUMAN_BALK'),next(r for r in tr if r['domain']=='MLB_USER_NORMAL')]
    remaining={r['id'] for r in selected if not observation_file(work,r['id'],cfg)}
    roots=[work/'cv_cache']+[Path(p).expanduser().resolve() for p in reuse_roots]
    for source_root in roots:
        if not source_root.exists():continue
        for p in source_root.rglob('observations.jsonl'):
            sid=p.parent.name
            if sid in remaining and import_observation(p,work,sid,cfg):remaining.remove(sid);print('Reused full observations:',sid,flush=True)
        if not remaining:break
    if remaining:
        (work/'cv_report').mkdir(parents=True,exist_ok=True)
        manifest=work/'cv_selected.jsonl'
        # Never expose targets, source titles or reviewer notes to the observation engine.
        clean=[{k:r[k] for k in ['id','visual','provided_annotations'] if k in r} for r in selected if r['id'] in remaining]
        lines(manifest,clean)
        settings=dict(data_root=str(root),cache_root=str(work/'cv_cache'),run_dir=str(work/'cv_report'),
            model_cache=str(work/'cv_models'),effective_manifest=str(manifest),selected_ids=[r['id'] for r in clean],
            measurements=cfg['measurements'],cv_config=cfg['cv_config'],rois={},pivot_sides={})
        write(work/'cv_config.json',settings)
        print('CV required:',len(remaining),'of',len(selected),flush=True)
        # Separate process frees all detector/pose GPU memory before Qwen is loaded.
        cv_python=worker_python()
        print('CV Python:',cv_python,flush=True)
        subprocess.run([cv_python,str(HERE/'cv/cv_worker.py'),'--config',str(work/'cv_config.json')],
                       env=worker_env(cv_python),check=True)
        for sid in remaining:
            if not import_observation(work/'cv_cache'/sid/'observations.jsonl',work,sid,cfg):raise ValueError('Unverified CV cache: '+sid)
    packets=[]
    for n,r in enumerate(selected,1):
        clean={k:r[k] for k in ['id','visual','provided_annotations'] if k in r}
        p=build_packet(clean,root,observation_file(work,r['id'],cfg),work/'packets',cfg)
        packets.append(p);print('C packet',n,'/',len(selected),r['id'],'images',len(p['images']),flush=True)
    all_ready=validate_packets(work,tr+va,allow_missing=True)
    write(work/'packets/packets.json',all_ready);preview(work/'packets',all_ready)
    report=dict(ready=len(all_ready),expected=209,selected_this_run=len(selected),normal100_requested=True,format='C')
    write(work/'preparation_report.json',report)
    print('Preview:',work/'packets/index.html',flush=True);print(report,flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser();sub=p.add_subparsers(dest='command',required=True)
    a=sub.add_parser('init');a.add_argument('--data-zip',type=Path,required=True);a.add_argument('--work',type=Path,default=Path('work'))
    a=sub.add_parser('observe');a.add_argument('--work',type=Path,default=Path('work'));a.add_argument('--smoke',action='store_true');a.add_argument('--reuse-root',type=Path,action='append',default=[])
    a=p.parse_args()
    if a.command=='init':init(a.data_zip,a.work)
    else:observe(a.work,a.smoke,a.reuse_root)
