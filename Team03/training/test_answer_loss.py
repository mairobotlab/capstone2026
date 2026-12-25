"""Verify real Transformers Qwen3-VL / PEFT loss and gradients on tiny CPU models.
No pretrained 8B weights are downloaded. This is not an RTX4090 memory benchmark.
"""
from pathlib import Path
import json
import sys
import unittest

ROOT=Path(__file__).resolve().parent
if (ROOT/'.qa_deps').is_dir():sys.path.insert(0,str(ROOT/'.qa_deps'))
import numpy as np
import torch
from transformers import Qwen3VLConfig,Qwen3VLForConditionalGeneration
from peft import LoraConfig,get_peft_model
from qwen_train import supervised_forward,clear_rope


def tiny():
    config=Qwen3VLConfig(
        text_config=dict(vocab_size=256,hidden_size=64,intermediate_size=128,num_hidden_layers=2,
            num_attention_heads=4,num_key_value_heads=2,head_dim=16,max_position_embeddings=512,
            rope_scaling={'rope_type':'default','mrope_section':[2,3,3]},attention_dropout=0.),
        vision_config=dict(depth=2,hidden_size=32,intermediate_size=64,num_heads=4,
            out_hidden_size=64,num_position_embeddings=64,deepstack_visual_indexes=[0,1]),
        image_token_id=250,video_token_id=251,vision_start_token_id=252,vision_end_token_id=253)
    config._attn_implementation='sdpa'
    base=Qwen3VLForConditionalGeneration(config)
    targets=[n for n,_ in base.named_modules() if 'language_model.layers.' in n and n.rsplit('.',1)[-1] in {'q_proj','k_proj','v_proj','o_proj'}]
    model=get_peft_model(base,LoraConfig(r=2,lora_alpha=4,lora_dropout=0.,target_modules=targets,task_type='CAUSAL_LM'))
    with torch.no_grad():
        for n,p in model.named_parameters():
            if 'lora_B' in n:p.normal_(0,.02)
    model.enable_input_require_grads()
    model.gradient_checkpointing_enable(gradient_checkpointing_kwargs={'use_reentrant':False})
    model.train()
    return model


def fixture(images=13):
    ids=[1,12,13]+[token for _ in range(images) for token in [252,250,250,250,250,253]]+[20,21]+list(range(50,58))
    input_ids=torch.tensor([ids]);labels=torch.full_like(input_ids,-100);labels[:,-8:]=input_ids[:,-8:]
    batch=dict(input_ids=input_ids,attention_mask=torch.ones_like(input_ids),labels=labels)
    if images:
        batch.update(pixel_values=torch.randn(images*16,3*2*16*16),image_grid_thw=torch.tensor([[1,4,4]]*images))
    return batch


def loss_and_gradients(model,batch,selected):
    clear_rope(model);model.zero_grad(set_to_none=True)
    out=supervised_forward(model,batch) if selected else model(**batch,use_cache=False,return_dict=True)
    out.loss.backward()
    gradients={n:p.grad.detach().clone() for n,p in model.named_parameters() if p.requires_grad and p.grad is not None}
    return float(out.loss.detach()),gradients,tuple(out.logits.shape)


class AnswerLossTests(unittest.TestCase):
    def test_thirteen_images_same_loss_and_lora_gradients(self):
        torch.manual_seed(42);torch.set_num_threads(2)
        model=tiny();batch=fixture(13)
        before,bgrad,bshape=loss_and_gradients(model,batch,False)
        after,agrad,ashape=loss_and_gradients(model,batch,True)
        self.assertEqual(bgrad.keys(),agrad.keys());self.assertTrue(bgrad)
        self.assertLess(abs(before-after),1e-6)
        max_error=max(float((bgrad[n]-agrad[n]).abs().max()) for n in bgrad)
        for n in bgrad:torch.testing.assert_close(bgrad[n],agrad[n],rtol=3e-5,atol=2e-7)
        self.assertGreater(sum(float(g.abs().sum()) for g in agrad.values()),0.)
        self.assertEqual(ashape,(1,8,256));self.assertEqual(bshape[1],batch['input_ids'].shape[1])
        report=dict(real_model_class='Qwen3VLForConditionalGeneration',test_size='tiny random CPU model; not pretrained 8B',
            lora=True,gradient_checkpointing=True,image_count=13,full_loss=before,selected_loss=after,
            full_logits_shape=bshape,selected_logits_shape=ashape,lora_gradient_tensors=len(agrad),max_gradient_absolute_error=max_error,
            loss_and_gradient_equivalence_passed=True,GPU_memory_benchmark_performed=False)
        (ROOT/'answer_loss_qa.json').write_text(json.dumps(report,indent=2),encoding='utf-8')

    def test_noncontiguous_targets_causal_shift_and_invalid_mask(self):
        torch.manual_seed(17);model=tiny();batch=fixture(0)
        batch['labels'][:,-5]=-100
        before,bgrad,_=loss_and_gradients(model,batch,False)
        after,agrad,shape=loss_and_gradients(model,batch,True)
        self.assertLess(abs(before-after),1e-6);self.assertEqual(shape[1],7)
        for n in bgrad:torch.testing.assert_close(bgrad[n],agrad[n],rtol=3e-5,atol=2e-7)
        batch['labels'].fill_(-100)
        with self.assertRaisesRegex(ValueError,'No supervised'):supervised_forward(model,batch)
        batch={k:v.repeat((2,)+(1,)*(v.ndim-1)) for k,v in batch.items()}
        with self.assertRaisesRegex(ValueError,'batch-size-1'):supervised_forward(model,batch)


if __name__=='__main__':unittest.main()
