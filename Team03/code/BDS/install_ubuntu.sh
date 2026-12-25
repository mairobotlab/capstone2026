#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
if command -v uv >/dev/null 2>&1; then
  uv_bin="$(command -v uv)"
elif [ -x "$HOME/.local/bin/uv" ]; then
  uv_bin="$HOME/.local/bin/uv"
else
  echo 'uv is required. Install uv for your user account; see README.txt.'
  exit 1
fi
if [ ! -f .venv/pyvenv.cfg ]; then
  if [ -e .venv ]; then echo '.venv exists but is not a venv. Nothing was deleted.'; exit 1; fi
  "$uv_bin" venv --python 3.12 --seed .venv
fi
BDS_SETUP_PY="$PWD/.venv/bin/python"
"$BDS_SETUP_PY" -c 'import sys; assert sys.version_info[:2]==(3,12), "Python 3.12 required"'
"$uv_bin" pip install --python "$BDS_SETUP_PY" 'torch==2.7.1' 'torchvision==0.22.1' --index-url https://download.pytorch.org/whl/cu128
"$BDS_SETUP_PY" - <<'PY'
from pathlib import Path
import importlib.metadata as m
Path('torch-constraints.local.txt').write_text(''.join(n+'=='+m.version(n)+'\n' for n in ('torch','torchvision')))
PY
"$uv_bin" pip install --python "$BDS_SETUP_PY" -c torch-constraints.local.txt -r requirements-runtime.txt
"$uv_bin" pip check --python "$BDS_SETUP_PY"
# Avoid rtmlib pulling in the CPU onnxruntime package alongside the GPU build.
"$uv_bin" pip install --python "$BDS_SETUP_PY" --no-deps 'rtmlib==0.0.16'
export BDS_PYTHON="$BDS_SETUP_PY"
source BDS_Lab_CInput_20261206/env_lab.sh
"$BDS_PYTHON" check_install.py --gpu
echo 'Installation checks passed. Run bash start_server.sh.'
echo 'For a real CV CUDA forward check: .venv/bin/python check_install.py --cv-forward'
