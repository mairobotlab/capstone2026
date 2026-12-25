#!/usr/bin/env bash
# User-facing setup entry point. Existing platform source is kept under BDS/.
set -euo pipefail
BDS_DIST_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$BDS_DIST_DIR"

if [ "$(uname -s)" != Linux ] || [ "$(uname -m)" != x86_64 ]; then
  echo '이 배포본은 64비트(x86_64) Ubuntu Linux 서버용입니다.' >&2
  exit 1
fi
if ! command -v python3 >/dev/null 2>&1; then
  echo 'Python 3 기본 명령을 사용할 수 없습니다. 운영체제의 Python 3를 준비한 뒤 다시 실행하세요.' >&2
  exit 1
fi
if ! command -v nvidia-smi >/dev/null 2>&1 || ! nvidia-smi >/dev/null 2>&1; then
  echo 'NVIDIA GPU 또는 드라이버를 확인할 수 없습니다. 드라이버 설치 상태를 확인하세요.' >&2
  exit 1
fi
if [ ! -f BDS/install_ubuntu.sh ]; then
  echo 'BDS 폴더가 없습니다. 제출 ZIP 전체를 압축 해제하세요.' >&2
  exit 1
fi

echo '[1/3] 설치 준비'
if ! command -v uv >/dev/null 2>&1 && [ ! -x "$HOME/.local/bin/uv" ]; then
  BDS_BOOTSTRAP_FILE="$(mktemp "${TMPDIR:-/tmp}/bds-setup.XXXXXXXX")"
  trap 'rm -f -- "$BDS_BOOTSTRAP_FILE"' EXIT
  if command -v curl >/dev/null 2>&1; then
    curl --fail --location --silent --show-error --proto '=https' \
      https://astral.sh/uv/install.sh -o "$BDS_BOOTSTRAP_FILE"
  elif command -v wget >/dev/null 2>&1; then
    wget --https-only -q https://astral.sh/uv/install.sh -O "$BDS_BOOTSTRAP_FILE"
  else
    echo '설치 파일 다운로드에 필요한 curl 또는 wget을 준비하세요.' >&2
    exit 1
  fi
  sh "$BDS_BOOTSTRAP_FILE"
  export PATH="$HOME/.local/bin:$PATH"
fi

echo '[2/3] 프로그램 환경 설치'
bash "$BDS_DIST_DIR/BDS/install_ubuntu.sh"
echo '[3/3] 설치 완료'
echo '같은 폴더에서 bash start.sh 를 실행한 뒤 http://127.0.0.1:8000 으로 접속하세요.'
