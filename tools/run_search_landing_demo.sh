#!/usr/bin/env bash
set -euo pipefail
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PY="${PYTHON_BIN:-/root/erc_mavsdk_venv/bin/python}"

"$PY" "$REPO_DIR/scripts/erc_search_path_no_probe_hover_fast_land.py" \
  --speed 0.22 \
  --vertical-speed 0.18 \
  --search-hold 0 \
  --pre-land-hold 7 \
  --descent-hold 2.5 \
  --final-hover-alt 0.08 \
  --land-correction-east 0.40 \
  --land-correction-north -0.20 \
  --use-action-land
