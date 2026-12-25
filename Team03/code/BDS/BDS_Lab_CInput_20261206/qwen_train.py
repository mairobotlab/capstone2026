"""Actual Qwen3-VL LoRA optimization on clip-level visual + measured inputs."""
from pathlib import Path
from collections import Counter
import hashlib
import json
import math
from PIL import Image
from measurements import RULE_TEXT
from seed_tools import write_json,write_jsonl,read_jsonl

MODEL_ID='Qwen/Qwen3-VL-8B-Instruct'
MODEL_REVISION='0c351dd01ed87e9c1b53cbc748cba10e6187ff3b'
LOSS_IMPLEMENTATION='answer_positions_causal_ce_v1'


def round_numbers(x):
    if isinstance(x,float):return round(x,4) if math.isfinite(x) else None
    if isinstance(x,dict):return {k:round_numbers(v) for k,v in x.items()}
    if isinstance(x,list):return [round_numbers(v) for v in x]
    return x


def prompt_text(packet):
    # No class, action code, reviewer notes, source title, split or domain names here.
    return ('투수 동작의 연구용 영상 단위 보크/정상 분류를 수행하세요. 아래 관측은 확정 판정이 아닙니다. '
        '시간 순서의 투수 장면, 발 확대, 측정값, 움직임 그래프 1장, 연속 16프레임 타일 1장과 규칙을 함께 참고하세요. '
        '그래프는 전체 관절 관측의 이동량이며, 음영은 실험용 저동작 후보입니다. 확정된 완전 정지나 보크 판정이 아닙니다. '
        '타일은 왼쪽에서 오른쪽, 위에서 아래 순서의 실제 연속 프레임입니다. 여러 구간이 있으면 전체 표본에서 보크 동작 유무를 판단하세요. '
        '관측 누락을 부재로 단정하지 마세요. 답은 JSON {"balk": true} 또는 {"balk": false}만 출력하세요. '
        '아래 규칙은 입력 문맥이며 관측 단계가 만든 정답은 제공되지 않습니다.\n'
        +RULE_TEXT+'\nOBSERVATIONS:\n'+json.dumps(round_numbers(packet['measurements']),ensure_ascii=False,separators=(',',':')))


def target_text(row):
    if not row.get('supervised_eligible') or row.get('binary_target') not in {'BALK','NOT_BALK'}:
        raise ValueError('Unapproved target cannot enter supervised training: '+row['id'])
    return json.dumps({'balk':row['binary_target']=='BALK'},separators=(',',':'))


def completion_mask(prefix,full):
    n=len(prefix)
    if len(full)<=n or full[:n]!=prefix:raise ValueError('Assistant mask prefix mismatch; refuse training on prompt or image tokens')
    return [-100]*n+full[n:]


def clear_rope(model):
    for m in model.modules():
        if hasattr(m,'rope_deltas'):m.rope_deltas=None


IMAGE_BUDGETS={'pitcher_crop':65536,'feet_crop':65536,'motion_graph':262144,'consecutive_tile':589824}

def fit_image(image,budget):
    # Explicit recorded resolution budgets, never silent removal of graph/tile or sparse frames.
    scale=min(1.,math.sqrt(budget/(image.width*image.height)))
    w=max(32,int(image.width*scale)//32*32);h=max(32,int(image.height*scale)//32*32)
    while w*h>budget:
        if w>=h:w-=32
        else:h-=32
    return image.resize((w,h),Image.Resampling.BICUBIC)

class ClipCollator:
    def __init__(self,processor,packets,cache,max_tokens=14000,max_images=13):
        if max_images<3:raise ValueError('MAX_IMAGES must be at least 3')
        self.processor=processor;self.packets={p['id']:p for p in packets};self.cache=Path(cache)
        self.max_tokens=max_tokens;self.max_images=max_images

    def encode(self,row,training=False):
        import torch
        p=self.packets[row['id']];records=p['images']
        counts=Counter(r['view'] for r in records)
        if len(records)!=13 or len(records)>self.max_images or counts!=Counter({'pitcher_crop':10,'feet_crop':1,'motion_graph':1,'consecutive_tile':1}):
            raise ValueError('C format requires all 13 images; no automatic omission or truncation')
        images=[]
        try:
            content=[dict(type='text',text=prompt_text(p))]
            for r in records:
                with Image.open(self.cache/r['path']) as im:
                    rgb=im.convert('RGB');images.append(fit_image(rgb,IMAGE_BUDGETS[r['view']]));rgb.close()
                caption=r.get('caption') or f'Frame {r["frame"]}; view={r["view"]}; encoded_time={r.get("time_s")}. '
                content.extend([dict(type='text',text=caption),
                                dict(type='image',image=images[-1])])
            messages=[dict(role='user',content=content)]
            prefix=self.processor.apply_chat_template(messages,tokenize=False,add_generation_prompt=True)
            encoded=self.processor(text=[prefix],images=images,padding=False,return_tensors='pt')
            encoded.pop('token_type_ids',None)
            if training:
                full_messages=messages+[dict(role='assistant',content=[dict(type='text',text=target_text(row))])]
                full_text=self.processor.apply_chat_template(full_messages,tokenize=False,add_generation_prompt=False)
                full=self.processor(text=[full_text],images=images,padding=False,return_tensors='pt')
                full.pop('token_type_ids',None)
                labels=completion_mask(encoded['input_ids'][0].tolist(),full['input_ids'][0].tolist())
                full['labels']=torch.tensor([labels],dtype=torch.long)
                encoded=full
            if encoded['input_ids'].shape[1]>self.max_tokens:
                raise ValueError(f'{row["id"]}: token budget exceeded. Stop and choose an explicit new resolution protocol; no silent truncation.')
            grid=encoded.get('image_grid_thw')
            if grid is None or len(grid)!=13:raise ValueError('Processor did not encode all 13 images')
            self.last_input_audit=dict(id=row['id'],image_count=len(images),views=[r['view'] for r in records],
                resized_sizes=[list(im.size) for im in images],image_grid_thw=grid.tolist(),input_tokens=int(encoded['input_ids'].shape[1]))
            return encoded
        finally:
            for im in images:im.close()

    def __call__(self,rows):
        import torch
        if len(rows)!=1:raise ValueError('Use per_device batch size 1 for variable visual tokens')
        batch=self.encode(rows[0],training=True)
        # Source action labels are weaker than the human-reviewed MLB labels.
        batch['sample_weight']=torch.tensor(.35 if rows[0]['domain']=='AIHUB_STAGED' else 1.)
        return batch


def load_base(max_pixels=589824,use_4bit=True):
    import torch
    from transformers import AutoProcessor,Qwen3VLForConditionalGeneration,BitsAndBytesConfig
    if not torch.cuda.is_available():raise RuntimeError('GPU runtime required')
    dtype=torch.bfloat16 if torch.cuda.is_bf16_supported() else torch.float16
    kwargs={}
    if use_4bit:
        kwargs['quantization_config']=BitsAndBytesConfig(load_in_4bit=True,bnb_4bit_quant_type='nf4',
            bnb_4bit_use_double_quant=True,bnb_4bit_compute_dtype=dtype,llm_int8_skip_modules=['visual','lm_head'])
    model=Qwen3VLForConditionalGeneration.from_pretrained(MODEL_ID,revision=MODEL_REVISION,
        dtype=dtype,device_map={'':0},attn_implementation='sdpa',**kwargs)
    processor=AutoProcessor.from_pretrained(MODEL_ID,revision=MODEL_REVISION,min_pixels=4096,max_pixels=max_pixels)
    ip=processor.image_processor
    for key,value in [('min_pixels',4096),('max_pixels',max_pixels)]:
        if hasattr(ip,key):setattr(ip,key,value)
    if isinstance(getattr(ip,'size',None),dict) and 'longest_edge' in ip.size:
        ip.size={**ip.size,'shortest_edge':4096,'longest_edge':max_pixels}
    return model,processor


def attach_lora(base,rank=8):
    import torch
    from peft import prepare_model_for_kbit_training,LoraConfig,get_peft_model
    if getattr(base,'is_loaded_in_4bit',False):
        base=prepare_model_for_kbit_training(base,use_gradient_checkpointing=True,
            gradient_checkpointing_kwargs={'use_reentrant':False})
    else:
        for p in base.parameters():p.requires_grad=False
        base.enable_input_require_grads()
    targets=[n for n,_ in base.named_modules() if 'language_model.layers.' in n and n.rsplit('.',1)[-1] in {'q_proj','k_proj','v_proj','o_proj'}]
    if not targets:raise ValueError('Qwen language attention modules not found')
    model=get_peft_model(base,LoraConfig(r=rank,lora_alpha=2*rank,lora_dropout=.05,
        bias='none',task_type='CAUSAL_LM',target_modules=targets))
    names=[n for n,p in model.named_parameters() if p.requires_grad]
    if not names or any('lora_' not in n or 'visual' in n for n in names):raise ValueError('Unexpected trainable parameters')
    dtype=torch.bfloat16 if torch.cuda.is_bf16_supported() else torch.float16
    for n,m in model.named_modules():
        if n.endswith('.visual'):m.to(dtype=dtype)
    model.config.text_config.use_cache=False;model.print_trainable_parameters()
    return model


def supervised_forward(model,batch):
    """Exact masked causal CE without materializing vocabulary logits for prompt/image positions.

    All input_ids and visual tensors still go through the full transformer. Hidden position
    j-1 predicts target label j. Only ignored CE rows and the unused last prediction are omitted.
    Transformers 4.57.1's Qwen3-VL supports tensor logits_to_keep before its LM head.
    """
    import torch
    import torch.nn.functional as F
    inputs=dict(batch);labels=inputs.pop('labels')
    if labels.ndim!=2 or labels.shape[0]!=1 or inputs['input_ids'].shape!=labels.shape:
        raise ValueError('Answer-only logits require the existing unpadded batch-size-1 contract')
    if 'logits_to_keep' in inputs or 'sample_weight' in inputs:
        raise ValueError('Unexpected training control fields')
    positions=torch.nonzero(labels[0,1:]!=-100,as_tuple=False).flatten()
    if positions.numel()==0:raise ValueError('No supervised next-token targets')
    outputs=model(**inputs,use_cache=False,logits_to_keep=positions,return_dict=True)
    if outputs.logits.ndim!=3 or outputs.logits.shape[:2]!=(1,positions.numel()):
        raise ValueError('Model did not honor selected answer logit positions')
    targets=labels[0,positions+1].to(outputs.logits.device)
    loss=F.cross_entropy(outputs.logits[0].float(),targets,reduction='mean')
    outputs['loss']=loss
    return outputs


def gradient_check(model,collator,row):
    import torch
    clear_rope(model);model.train();model.zero_grad(set_to_none=True)
    batch={k:v.to('cuda:0') for k,v in collator.encode(row,True).items()}
    torch.cuda.reset_peak_memory_stats()
    with torch.autocast('cuda',dtype=torch.bfloat16 if torch.cuda.is_bf16_supported() else torch.float16):out=supervised_forward(model,batch)
    if not torch.isfinite(out.loss):raise ValueError('Nonfinite loss')
    out.loss.backward()
    grads=[p.grad for p in model.parameters() if p.requires_grad and p.grad is not None]
    if not grads or not all(torch.isfinite(g).all().item() for g in grads):raise ValueError('Missing/nonfinite LoRA gradients')
    norm=sum(g.detach().float().norm().item() for g in grads)
    if norm<=0:raise ValueError('Zero LoRA gradient')
    report=dict(loss=float(out.loss.detach()),gradient_norm_sum=norm,supervised_tokens=int((batch['labels'][:,1:]!=-100).sum()),
        input_tokens=batch['input_ids'].shape[1],logit_positions=out.logits.shape[1],
        loss_implementation=LOSS_IMPLEMENTATION,peak_allocated_GiB=round(torch.cuda.max_memory_allocated()/2**30,3),
        peak_reserved_GiB=round(torch.cuda.max_memory_reserved()/2**30,3))
    model.zero_grad(set_to_none=True);del batch,out,grads;torch.cuda.empty_cache()
    return report


def parse_prediction(text):
    try:
        obj=json.loads(text.strip())
        return obj['balk'] if isinstance(obj,dict) and set(obj)=={'balk'} and type(obj['balk']) is bool else None
    except (ValueError,TypeError,KeyError):return None


def metrics(rows,predictions):
    byid={p['id']:p for p in predictions};tp=tn=fp=fn=invalid_pos=invalid_neg=0
    for row in rows:
        truth=row['binary_target']=='BALK';pred=byid[row['id']]['prediction']
        if pred is None:
            if truth:invalid_pos+=1
            else:invalid_neg+=1
        elif truth and pred:tp+=1
        elif not truth and not pred:tn+=1
        elif pred:fp+=1
        else:fn+=1
    pos=tp+fn+invalid_pos;neg=tn+fp+invalid_neg
    recall=tp/pos if pos else None;specificity=tn/neg if neg else None
    return dict(n=len(rows),tp=tp,tn=tn,fp=fp,fn=fn,invalid_positive=invalid_pos,invalid_negative=invalid_neg,
        accuracy=(tp+tn)/len(rows) if rows else None,precision=tp/(tp+fp) if tp+fp else None,
        recall=recall,specificity=specificity,normal_false_positive_rate=fp/neg if neg else None,
        balanced_accuracy=(recall+specificity)/2 if recall is not None and specificity is not None else None,
        invalid_rate=(invalid_pos+invalid_neg)/len(rows) if rows else None)


def evaluate(model,collator,rows,folder):
    import torch
    folder=Path(folder);folder.mkdir(parents=True,exist_ok=True);model.eval();predictions=[]
    old_cache=model.config.text_config.use_cache;model.config.text_config.use_cache=True
    try:
        for row in rows:
            clear_rope(model)
            batch={k:v.to('cuda:0') for k,v in collator.encode(row,False).items()}
            with torch.inference_mode():output=model.generate(**batch,max_new_tokens=32,do_sample=False,use_cache=True)
            text=collator.processor.batch_decode(output[:,batch['input_ids'].shape[1]:],skip_special_tokens=True)[0]
            predictions.append(dict(id=row['id'],prediction=parse_prediction(text),text=text))
            write_jsonl(folder/'predictions.jsonl',predictions)
            del batch,output
        report={'all':metrics(rows,predictions)}
        for key,subset in [('MLB_human',[r for r in rows if r['domain'].startswith('MLB') and r['human_confirmed']]),
                           ('studio_source_labels',[r for r in rows if r['domain']=='AIHUB_STAGED']),
                           ('legacy_validation21',[r for r in rows if r['label_source']!='user_declared_normal_20261206']),
                           ('new_normal20_user_declared',[r for r in rows if r['label_source']=='user_declared_normal_20261206'])]:
            report[key]=metrics(subset,predictions)
        write_json(folder/'metrics.json',report)
        return report
    finally:model.config.text_config.use_cache=old_cache


def adapter_fingerprint(model):
    h=hashlib.sha256()
    for n,p in model.named_parameters():
        if p.requires_grad:h.update(n.encode());h.update(p.detach().float().cpu().numpy().tobytes())
    return h.hexdigest()


def train(model,processor,collator,train_rows,val_rows,output,epochs=3,smoke=False,resume=None,learning_rate=5e-5):
    import torch
    from transformers import Trainer,TrainingArguments,set_seed,TrainerCallback
    from colab_support import mark_checkpoint,mark_adapter
    output=Path(output)
    if (output/'adapter').exists():raise FileExistsError('Completed adapter exists; choose a new RUN_NAME to preserve results')
    output.mkdir(parents=True,exist_ok=True);set_seed(20261125)
    assert all(r['split']=='train' and r['supervised_eligible'] for r in train_rows)
    assert all(r['split']=='val' for r in val_rows)
    assert not {r['group_id'] for r in train_rows}&{r['group_id'] for r in val_rows}
    human_val=[r for r in val_rows if r['human_confirmed']]
    if {r['binary_target'] for r in human_val}!={'BALK','NOT_BALK'}:raise ValueError('MLB validation needs both classes')
    protocol=dict(train_ids=[r['id'] for r in train_rows],val_ids=[r['id'] for r in human_val],epochs=epochs,
                  max_tokens=collator.max_tokens,max_images=collator.max_images,model_revision=MODEL_REVISION,smoke=smoke,learning_rate=learning_rate,
                  loss_implementation=LOSS_IMPLEMENTATION)
    protocol_path=output/'training_protocol.json'
    if protocol_path.exists() and json.loads(protocol_path.read_text())!=protocol:raise ValueError('Resume protocol mismatch')
    write_json(protocol_path,protocol)
    class Rows:
        def __init__(self,rows):self.rows=rows
        def __len__(self):return len(self.rows)
        def __getitem__(self,i):return self.rows[i]
    class PersistentCheckpoint(TrainerCallback):
        def on_save(self,args,state,control,**kwargs):
            mark_checkpoint(Path(args.output_dir)/f'checkpoint-{state.global_step}')
    class WeightedTrainer(Trainer):
        def compute_loss(self,model,inputs,return_outputs=False,num_items_in_batch=None):
            inputs=dict(inputs);weight=inputs.pop('sample_weight')
            clear_rope(model);outputs=supervised_forward(model,inputs);loss=outputs.loss*weight.to(outputs.loss.device)
            return (loss,outputs) if return_outputs else loss
    args=TrainingArguments(output_dir=str(output/'checkpoints'),num_train_epochs=epochs,max_steps=2 if smoke else -1,
        per_device_train_batch_size=1,per_device_eval_batch_size=1,gradient_accumulation_steps=4,
        learning_rate=learning_rate,warmup_ratio=.1,lr_scheduler_type='cosine',weight_decay=.01,max_grad_norm=1.,
        bf16=torch.cuda.is_bf16_supported(),fp16=not torch.cuda.is_bf16_supported(),
        gradient_checkpointing=True,gradient_checkpointing_kwargs={'use_reentrant':False},optim='adamw_torch',
        eval_strategy='epoch',save_strategy='epoch',save_total_limit=2,load_best_model_at_end=True,
        metric_for_best_model='eval_loss',greater_is_better=False,prediction_loss_only=True,
        logging_steps=1,report_to='none',remove_unused_columns=False,dataloader_num_workers=0,
        dataloader_pin_memory=False,label_names=['labels'],seed=20261125,data_seed=20261125)
    trainer=WeightedTrainer(model=model,args=args,train_dataset=Rows(train_rows),eval_dataset=Rows(human_val),
                            data_collator=collator,processing_class=processor,callbacks=[PersistentCheckpoint()])
    trainer.model_accepts_loss_kwargs=False
    model.config.text_config.use_cache=False;before=adapter_fingerprint(model)
    result=trainer.train(resume_from_checkpoint=resume)
    after=adapter_fingerprint(model)
    if trainer.state.global_step<1 or before==after:raise RuntimeError('No confirmed optimizer update')
    adapter=output/'adapter';model.save_pretrained(adapter);processor.save_pretrained(adapter)
    report=dict(metrics=result.metrics,optimizer_steps=trainer.state.global_step,
        trainable_weights_changed=before!=after,adapter_sha_before=before,adapter_sha_after=after,
        best_checkpoint=trainer.state.best_model_checkpoint,best_val_loss=trainer.state.best_metric,
        train_count=len(train_rows),selection_validation_count=len(human_val),epochs_requested=epochs,learning_rate=learning_rate,
        studio_loss_weight=.35,human_loss_weight=1.,user_declared_normal_loss_weight=1.,binary_supervision_only=True,
        selected_by='human_MLB_validation_loss',adapter_path=str(adapter))
    report['loss_implementation']=LOSS_IMPLEMENTATION
    write_json(output/'training_report.json',report);write_json(output/'training_log.json',trainer.state.log_history)
    mark_adapter(output)
    return trainer,report


def load_adapter(path,max_pixels=589824,use_4bit=True):
    from peft import PeftModel
    base,processor=load_base(max_pixels,use_4bit)
    return PeftModel.from_pretrained(base,str(path),is_trainable=False),processor
