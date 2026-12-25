#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "$0")/env_lab.sh"
if command -v uv >/dev/null 2>&1; then
  installer=(uv pip install --python "$BDS_PYTHON")
elif [ -x "$HOME/.local/bin/uv" ]; then
  installer=("$HOME/.local/bin/uv" pip install --python "$BDS_PYTHON")
else
  installer=("$BDS_PYTHON" -m pip install)
fi
# Preserve the lab's functioning CUDA torch / torchvision pair.
"$BDS_PYTHON" -c 'import importlib.metadata as m; from pathlib import Path; Path("torch_constraints.txt").write_text("\n".join(n+"=="+m.version(n) for n in ("torch","torchvision"))+"\n")'
"${installer[@]}" -c torch_constraints.txt 'transformers==4.57.1' 'peft==0.17.1' 'accelerate==1.11.0' 'bitsandbytes==0.48.2' 'Pillow>=10,<13' 'matplotlib>=3.8,<4' 'numpy>=1.26,<3' 'ultralytics==8.3.221' 'lap>=0.5.12,<0.6' 'scipy>=1.10' 'tqdm>=4.66'
"${installer[@]}" --no-deps 'rtmlib==0.0.16'
bash "$(dirname "$0")/repair_ort_cuda.sh"
