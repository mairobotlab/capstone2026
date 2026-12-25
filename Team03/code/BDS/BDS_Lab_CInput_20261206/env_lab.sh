#!/usr/bin/env bash
# Source this file. The shared bundle owns its default environment.
BDS_CORE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export BDS_PYTHON="${BDS_PYTHON:-$BDS_CORE_DIR/../.venv/bin/python}"
export PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True
export PYTHONUNBUFFERED=1
export PYTHONNOUSERSITE=1
if [ ! -x "$BDS_PYTHON" ]; then
  echo "Python not found: $BDS_PYTHON. Run bash install_ubuntu.sh from the bundle root."
  return 1
fi
BDS_GPU_LIBS="$("$BDS_PYTHON" - <<'PY'
from pathlib import Path
import os,sys
p=Path(sys.prefix)
libs=sorted(p.glob('lib/python*/site-packages/nvidia/*/lib'))+sorted(p.glob('lib/python*/site-packages/torch/lib'))
print(os.pathsep.join(str(x) for x in libs))
PY
)"
if [ -n "$BDS_GPU_LIBS" ]; then export LD_LIBRARY_PATH="$BDS_GPU_LIBS${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"; fi
"$BDS_PYTHON" -c 'import sys,torch; print(sys.executable); print("CUDA:",torch.cuda.is_available()); print(torch.cuda.get_device_name(0) if torch.cuda.is_available() else "No GPU")'
