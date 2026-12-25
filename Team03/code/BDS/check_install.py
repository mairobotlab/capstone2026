"""Check files and configuration; optionally check GPU or actual CV forward."""
import argparse
import importlib.metadata as metadata
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parent
PLATFORM=ROOT/'bds_platform'

def check_files():
 cfg=json.loads((PLATFORM/'config.json').read_text(encoding='utf-8'))
 code=(PLATFORM/cfg['bds_code']).resolve();work=(PLATFORM/cfg['bds_work']).resolve()
 for rel in ['qwen_train.py','c_features.py','measurements.py','phase_core.py','cv/cv_engine.py','cv/cv_worker.py','env_lab.sh']:
  if not (code/rel).is_file():raise FileNotFoundError(code/rel)
 data=json.loads((work/'data/metadata/config.json').read_text(encoding='utf-8'))
 model=PLATFORM/'models'/cfg['default_model']
 m=json.loads((model/'model.json').read_text(encoding='utf-8'));ad=(model/m['adapter']).resolve()
 for rel in ['adapter_config.json','adapter_model.safetensors']:
  if not (ad/rel).is_file() or (ad/rel).stat().st_size==0:raise FileNotFoundError(ad/rel)
 assert m['measurements']['min_low_seconds']==.2
 assert m['motion_sequence'] and m['sequence_image_budget']==24
 assert data['settings']['max_tokens']==16000
 print('File/config checks passed. Default:',cfg['default_model'])
 return code,work

def gpu_check():
 import torch,torchvision,onnxruntime as ort,rtmlib
 from transformers import Qwen3VLForConditionalGeneration
 import bitsandbytes,peft,accelerate
 if not torch.cuda.is_available():raise RuntimeError('CUDA GPU unavailable')
 boxes=torch.tensor([[0.,0.,10.,10.],[0.,0.,10.,10.],[30.,30.,40.,40.]],device='cuda')
 assert torchvision.ops.nms(boxes,torch.tensor([.9,.8,.7],device='cuda'),.5).cpu().tolist()==[0,2]
 if 'CUDAExecutionProvider' not in ort.get_available_providers():raise RuntimeError('ONNX CUDA provider unavailable')
 print('GPU:',torch.cuda.get_device_name(0),'free GiB:',round(torch.cuda.mem_get_info()[0]/2**30,2))
 print({n:metadata.version(n) for n in ['torch','torchvision','transformers','peft','accelerate','bitsandbytes','onnxruntime-gpu','rtmlib']})
 print('Qwen weights were not loaded. ONNX library loading/pose forward requires --cv-forward.')

def main():
 p=argparse.ArgumentParser();p.add_argument('--gpu',action='store_true');p.add_argument('--cv-forward',action='store_true');a=p.parse_args()
 code,work=check_files()
 if a.gpu or a.cv_forward:gpu_check()
 if a.cv_forward:
  sys.path.insert(0,str(code));from cv_environment import worker_python,worker_env
  py=worker_python(root=code)
  subprocess.run([py,str(code/'cv_environment.py'),'verify','--output',str(work/'cv_gpu_verified.json')],env=worker_env(py),check=True)

if __name__=='__main__':main()
