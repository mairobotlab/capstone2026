#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
source ./env_lab.sh
if command -v uv >/dev/null 2>&1; then
  uv_bin="$(command -v uv)"
elif [ -x "$HOME/.local/bin/uv" ]; then
  uv_bin="$HOME/.local/bin/uv"
else
  echo 'uv is required to create the separate CV environment without sudo/ensurepip.'
  exit 1
fi
cv_env="$PWD/.venv_cv_cu128"
cv_python="$cv_env/bin/python"
"$BDS_PYTHON" cv_environment.py snapshot --output work/runtime_repair/main_before_cv_setup.json
if [ ! -f "$cv_env/pyvenv.cfg" ]; then
  if [ -e "$cv_env" ]; then
    echo "Target exists but is not a virtual environment: $cv_env. No deletion performed."
    exit 1
  fi
  "$uv_bin" venv --python "$BDS_PYTHON" "$cv_env"
fi
# Refuse accidental installation into the original training environment, including symlink aliases.
main_prefix="$("$BDS_PYTHON" -c 'import os,sys; print(os.path.realpath(sys.prefix))')"
cv_prefix="$("$cv_python" -c 'import os,sys; print(os.path.realpath(sys.prefix))')"
if [ "$main_prefix" = "$cv_prefix" ]; then
  echo 'CV environment must be separate from the Qwen environment.'
  exit 1
fi
"$uv_bin" pip install --python "$cv_python" 'torch==2.7.1' 'torchvision==0.22.1' --index-url https://download.pytorch.org/whl/cu128
"$cv_python" -c 'from pathlib import Path; import importlib.metadata as m; Path("work/runtime_repair/cv_torch_constraints.txt").write_text("".join(n+"=="+m.version(n)+"\n" for n in ("torch","torchvision")))'
"$uv_bin" pip install --python "$cv_python" -c work/runtime_repair/cv_torch_constraints.txt \
  'numpy==1.26.4' 'scipy==1.15.3' 'opencv-python==4.11.0.86' 'Pillow>=10,<13' \
  'matplotlib>=3.8,<4' 'ultralytics==8.3.221' 'lap==0.5.12' 'tqdm>=4.66' 'onnxruntime-gpu==1.22.0'
"$uv_bin" pip install --python "$cv_python" --no-deps 'rtmlib==0.0.16'
"$cv_python" -c 'import torch,torchvision,onnxruntime,rtmlib; assert torch.version.cuda=="12.8"; assert onnxruntime.__version__=="1.22.0"; print("CV packages imported successfully")'
"$BDS_PYTHON" cv_environment.py launch --python "$cv_python" -- \
  cv_environment.py verify --output work/runtime_repair/cv_env_verified.json
"$BDS_PYTHON" cv_environment.py compare --before work/runtime_repair/main_before_cv_setup.json
"$BDS_PYTHON" -c 'from pathlib import Path; import json; p=Path("work/runtime_repair/cv_env_verified.json"); q=Path(".venv_cv_cu128/bds_cv_ready.json"); q.write_text(json.dumps(json.loads(p.read_text()),indent=2),encoding="utf-8")'
echo 'CV 환경 준비 완료. prepare.py가 별도 환경을 자동으로 사용합니다.'
