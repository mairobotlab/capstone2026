#!/usr/bin/env bash
# Start the environment prepared by install.sh, independent of the caller's cwd.
set -euo pipefail
BDS_DIST_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [ ! -x "$BDS_DIST_DIR/BDS/.venv/bin/python" ]; then
  echo '설치된 실행 환경이 없습니다. 먼저 bash install.sh 를 실행하세요.' >&2
  exit 1
fi
export BDS_PYTHON="$BDS_DIST_DIR/BDS/.venv/bin/python"
echo '접속 주소: http://127.0.0.1:8000'
echo '종료하려면 이 터미널에서 Ctrl+C를 누르세요.'
exec bash "$BDS_DIST_DIR/BDS/start_server.sh"
