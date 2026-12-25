#!/usr/bin/env bash
# source env_lab.sh (no sudo, reuse working GPU environment)
export BDS_PYTHON="${BDS_PYTHON:-/home/gpu/shared_dir/bds/BDS_Lab4090/.venv/bin/python}"
export PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True
export PYTHONUNBUFFERED=1
if [ ! -x "$BDS_PYTHON" ]; then
  echo "Missing Python: $BDS_PYTHON. Set BDS_PYTHON to your existing GPU venv."
  return 1
fi
if [ -x /home/gpu/shared_dir/bds/BDS_Lab4090/tools/bds-cc ]; then
  export CC=/home/gpu/shared_dir/bds/BDS_Lab4090/tools/bds-cc
elif command -v gcc >/dev/null 2>&1; then
  export CC="$(command -v gcc)"
elif command -v cc >/dev/null 2>&1; then
  export CC="$(command -v cc)"
else
  echo 'Compiler missing: restore the working tools/bds-cc wrapper before GPU training.'
  return 1
fi
"$BDS_PYTHON" -c 'import sys,torch; print(sys.executable); print("CUDA:",torch.cuda.is_available()); print(torch.cuda.get_device_name(0) if torch.cuda.is_available() else "No GPU")'

