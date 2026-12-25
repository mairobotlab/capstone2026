#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
source ./env_lab.sh
torch_cuda_major="$("$BDS_PYTHON" -c 'import torch; print((torch.version.cuda or "none").split(".")[0])')"
if [ "$torch_cuda_major" = 11 ]; then
  echo 'CUDA11 PyTorch detected. Keeping the training environment; preparing separate CUDA12.8 CV environment.'
  exec bash ./setup_cv_env.sh
fi
if command -v uv >/dev/null 2>&1; then
  uv_bin="$(command -v uv)"
elif [ -x "$HOME/.local/bin/uv" ]; then
  uv_bin="$HOME/.local/bin/uv"
else
  uv_bin=""
fi

# Select from torch.version.cuda, NOT the maximum CUDA shown by nvidia-smi.
ort_spec="$("$BDS_PYTHON" ort_runtime.py plan)"
echo "Existing PyTorch kept; installing: $ort_spec"
cpu_ort="$("$BDS_PYTHON" -c 'import importlib.metadata as m; print(any(d.metadata["Name"].lower().replace("_","-")=="onnxruntime" for d in m.distributions()))')"
if [ -n "$uv_bin" ]; then
  if [ "$cpu_ort" = True ]; then
    "$uv_bin" pip uninstall --python "$BDS_PYTHON" onnxruntime
  fi
  "$uv_bin" pip install --python "$BDS_PYTHON" --reinstall --no-deps "$ort_spec"
  "$uv_bin" pip install --python "$BDS_PYTHON" -c work/runtime_repair/protected_constraints.txt "$ort_spec"
else
  if [ "$cpu_ort" = True ]; then
    "$BDS_PYTHON" -m pip uninstall -y onnxruntime
  fi
  "$BDS_PYTHON" -m pip install --force-reinstall --no-deps "$ort_spec"
  "$BDS_PYTHON" -m pip install -c work/runtime_repair/protected_constraints.txt "$ort_spec"
fi
"$BDS_PYTHON" ort_runtime.py check
