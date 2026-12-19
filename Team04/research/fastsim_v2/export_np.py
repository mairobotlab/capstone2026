"""Export a checkpoint (.pt, torch) to .npz for the numpy backend of policy.TeamPolicy (no torch needed to run it).
Usage: export_np.py <ckpt.pt> [out.npz]"""
import json
import sys

import numpy as np
import torch

ck = torch.load(sys.argv[1], map_location='cpu');out = sys.argv[2] if len(sys.argv) > 2 else sys.argv[1].replace('.pt', '.npz')
head_only = 'actor' not in ck and 'struct' in ck                # (option C: a composition head over B0's task layer)
actor = {} if head_only else ck['actor'] if 'actor' in ck else ck
arr = {f'actor/{k}': v.numpy() for k, v in actor.items()}
if head_only:
    arr.update({f'struct/{k}': v.numpy() for k, v in ck['struct'].items()})
if 'actor' in ck and ck.get('struct'):
    arr.update({f'struct/{k}': v.numpy() for k, v in ck['struct'].items()})
meta = {k: ck[k] for k in ('s_temp', 's_eps', 's_prior', 's_switch', 'c1', 'merge', 'set_feat', 'update', 'planned') if k in ck}
np.savez(out, meta=np.array(json.dumps(meta)), **arr)
print(out, len(arr), 'arrays', meta)
