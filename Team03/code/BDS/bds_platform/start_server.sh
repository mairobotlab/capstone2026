#!/usr/bin/env bash
set -euo pipefail
BDS_PLATFORM_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$BDS_PLATFORM_DIR"

# Refuse to load a second Qwen while another version owns the server port.
python3 - <<'PY'
import json, socket
from pathlib import Path
cfg = json.loads(Path('config.json').read_text(encoding='utf-8'))
model = Path('models') / cfg['default_model']
manifest = json.loads((model / 'model.json').read_text(encoding='utf-8'))
adapter = model / manifest.get('adapter', 'adapter')
if manifest.get('kind') == 'qwen':
    if not (adapter / 'adapter_config.json').is_file() or not any(adapter.glob('adapter_model*.safetensors')):
        raise SystemExit(f'선택한 모델 {model.name}의 어댑터 파일을 {adapter}에 넣은 뒤 실행하세요.')
with socket.socket() as s:
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        s.bind((cfg.get('host', '0.0.0.0'), int(cfg.get('port', 8000))))
    except OSError as e:
        raise SystemExit(f"서버 포트를 사용할 수 없습니다: {e}. 기존 server.py 터미널에서 Ctrl+C 후 다시 실행하세요. Cloudflare는 켜둬도 됩니다.")
print(f'BDS: {model.name} — 모델별 입력 구성은 model.json을 사용합니다.')
PY

BDS_CODE_DIR="$(python3 -c 'import json; print(json.load(open("config.json"))["bds_code"])')"
source "$BDS_CODE_DIR/env_lab.sh"
exec "${BDS_PYTHON:?env_lab.sh에서 BDS_PYTHON을 확인하세요}" -u "$BDS_PLATFORM_DIR/server.py"
