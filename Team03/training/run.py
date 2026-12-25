"""Pretrained Qwen baseline -> fresh 4-bit LoRA -> paired validation41 -> adapter reload."""
from pathlib import Path
import argparse,csv,gc,importlib.metadata,os,zipfile
os.environ.setdefault('PYTORCH_CUDA_ALLOC_CONF','expandable_segments:True')
from common import HERE,read,rows,sha,write,verify_data,identity
from prepare import validate_packets
from colab_support import completed_adapter,check_commit,committed_files,prepare_resume

def comparison(before,after,out):
    records=[dict(phase=phase,subset=group,**v) for phase,result in [('base_Qwen_C',before),('LoRA_C_train168',after)] for group,v in result.items()]
    write(out/'comparison.json',records)
    with (out/'comparison.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(records[0]));w.writeheader();w.writerows(records)

def export(out):
    path=out.parent/(out.name+'_results.zip')
    with zipfile.ZipFile(path,'w',zipfile.ZIP_DEFLATED,allowZip64=True) as z:
        for p in out.rglob('*'):
            if p.is_file() and 'checkpoints' not in p.relative_to(out).parts and p.suffix!='.lock':
                z.write(p,out.name+'/'+p.relative_to(out).as_posix())
    print('결과 ZIP:',path,flush=True)

def main():
    p=argparse.ArgumentParser();p.add_argument('--work',type=Path,default=Path('work'))
    p.add_argument('--stage',choices=['check','smoke','gradient','train'],default='train')
    p.add_argument('--run-name',default='main3_c_001');p.add_argument('--epochs',type=int,default=3)
    p.add_argument('--learning-rate',type=float,default=5e-5);p.add_argument('--resume-auto',action='store_true')
    a=p.parse_args();work=a.work.resolve()
    if Path(a.run_name).name!=a.run_name or a.run_name in {'.','..'}:raise ValueError('Simple run name required')
    if a.epochs<1 or not 0<a.learning_rate<=5e-5:raise ValueError('Invalid hyperparameters')
    tr,va,cfg=verify_data(work/'data',full=False);settings=cfg['settings']
    selected=tr+va
    if a.stage=='smoke':
        selected=[next(r for r in tr if r['domain']==d) for d in ['AIHUB_STAGED','MLB_HUMAN_BALK','MLB_USER_NORMAL']]
        if not a.run_name.startswith('smoke'):raise ValueError('Use --run-name smoke_c for smoke-only diagnostics')
    packets=validate_packets(work,selected)
    print('학습168 = 기존88 + 추가정상80 / 검증41 = 기존21 + 추가정상20',flush=True)
    print('입력: 주요 프레임10 + 발1 + 그래프1 + 연속16프레임 타일1 + 측정값. 영상/음성 텐서는 입력하지 않음.',flush=True)
    if a.stage=='check':return
    import fcntl,torch
    from transformers import set_seed
    from qwen_train import load_base,attach_lora,ClipCollator,evaluate,gradient_check,train,load_adapter,MODEL_ID,MODEL_REVISION,IMAGE_BUDGETS,LOSS_IMPLEMENTATION
    out=work/'runs'/a.run_name;out.mkdir(parents=True,exist_ok=True)
    with (out/'run.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        protocol=dict(model_id=MODEL_ID,model_revision=MODEL_REVISION,initialization='fresh_rank8_lora_on_base_Qwen',
            training_count=168,validation_count=41,legacy_validation_count=21,new_normal_validation_count=20,
            train_ids=[r['id'] for r in tr],val_ids=[r['id'] for r in va],
            dataset_identity=read(work/'data_identity.json'),settings=settings,image_budgets=IMAGE_BUDGETS,
            code_hash=identity({n:sha(HERE/n) for n in ['qwen_train.py','run.py','c_features.py','phase_core.py','stage_selector.py','prepare.py','measurements.py']}),
            packet_identity=identity(packets),epochs=a.epochs,learning_rate=a.learning_rate,
            loss_implementation=LOSS_IMPLEMENTATION,
            checkpoint_selection='original 11 human-reviewed MLB validation clips only',
            new_normal_labels='user-declared NOT_BALK; no individual human review',
            versions={n:importlib.metadata.version(n) for n in ['torch','transformers','peft','accelerate','bitsandbytes']},
            smoke_only=a.stage=='smoke')
        if (out/'protocol.json').exists() and read(out/'protocol.json')!=protocol:raise ValueError('Run input/config changed; use a new --run-name')
        write(out/'protocol.json',protocol)
        if check_commit(out,'run_complete_checksums.json'):print('이미 완료:',out,flush=True);export(out);return
        if not torch.cuda.is_available():raise RuntimeError('CUDA GPU required')
        free,total=torch.cuda.mem_get_info();print('GPU:',torch.cuda.get_device_name(0),'free GiB:',round(free/2**30,2),flush=True)
        if free<18*2**30:raise RuntimeError('여유 VRAM 18 GiB 미만. 다른 GPU 작업을 확인하세요. 입력을 자동 축소하지 않습니다.')
        set_seed(20261125)
        done=completed_adapter(out/'training')
        resume=prepare_resume(out/'training') if a.resume_auto and not done else None
        if not done and not a.resume_auto and list((out/'training/checkpoints').glob('checkpoint-*')):
            raise ValueError('Existing checkpoints: use --resume-auto')
        if done and a.stage=='train':
            model,processor=load_adapter(out/'training/adapter',settings['max_pixels'],True)
            collator=ClipCollator(processor,packets,work/'packets',settings['max_tokens'],13)
        else:
            base,processor=load_base(settings['max_pixels'],True)
            collator=ClipCollator(processor,packets,work/'packets',settings['max_tokens'],13)
            lengths=[]
            for n,row in enumerate(selected,1):
                batch=collator.encode(row,True);lengths.append(dict(collator.last_input_audit));del batch
                if n%10==0:print('입력 길이 확인',n,'/',len(selected),flush=True)
            write(out/'input_lengths_and_images.json',lengths)
            longest_id=max(lengths,key=lambda r:r['input_tokens'])['id'];longest=next(r for r in selected if r['id']==longest_id)
            if a.stage=='smoke':
                evaluate(base,collator,selected,out/'smoke_base_predictions')
            elif a.stage=='train' and not check_commit(out/'before','evaluation_complete.json'):
                print('학습 전 C 입력으로 검증41 평가',flush=True)
                evaluate(base,collator,va,out/'before')
                committed_files(out/'before','evaluation_complete.json',[out/'before/metrics.json',out/'before/predictions.jsonl'])
            model=attach_lora(base,rank=8);del base
            report=gradient_check(model,collator,longest)
            write(out/'gradient_check.json',dict(report,id=longest_id,image_count=13))
            print('기울기 검사 통과:',report,flush=True)
            if a.stage in {'smoke','gradient'}:
                del model,processor,collator;gc.collect();torch.cuda.empty_cache()
                print('사전 점검 완료. 이 단계에서는 optimizer 학습을 하지 않았습니다.',flush=True);return
            trainer,report=train(model,processor,collator,tr,va,out/'training',epochs=a.epochs,
                resume=str(resume) if resume else None,learning_rate=a.learning_rate)
            del trainer
        if not check_commit(out/'before','evaluation_complete.json'):raise ValueError('Missing baseline')
        after=evaluate(model,collator,va,out/'after');comparison(read(out/'before/metrics.json'),after,out)
        del model,processor,collator;gc.collect();torch.cuda.empty_cache()
        model,processor=load_adapter(out/'training/adapter',settings['max_pixels'],True)
        collator=ClipCollator(processor,packets,work/'packets',settings['max_tokens'],13)
        evaluate(model,collator,va[:1],out/'adapter_reload_check')
        if rows(out/'adapter_reload_check/predictions.jsonl')[0]['prediction']!=rows(out/'after/predictions.jsonl')[0]['prediction']:raise ValueError('Reload mismatch')
        write(out/'complete.json',dict(training_completed=True,train_count=168,validation_count=41,adapter_reload_verified=True,input_images=13))
        committed_files(out,'run_complete_checksums.json',[out/n for n in ['protocol.json','complete.json','comparison.json','comparison.csv','before/metrics.json','before/predictions.jsonl','after/metrics.json','after/predictions.jsonl']])
        del model,processor,collator;gc.collect();torch.cuda.empty_cache();export(out)
        print('학습·검증·어댑터 재로딩 완료:',out,flush=True)

if __name__=='__main__':main()
