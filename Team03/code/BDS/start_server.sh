#!/usr/bin/env bash
set -euo pipefail
BDS_SHARE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$BDS_SHARE_DIR/bds_platform/start_server.sh"
