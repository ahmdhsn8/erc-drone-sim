#!/usr/bin/env bash
set -euo pipefail
PX4_DIR="${PX4_DIR:-/root/PX4-Autopilot-v116}"
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

mkdir -p "$PX4_DIR/Tools/simulation/gz/worlds/media/textures"
cp "$REPO_DIR/worlds/erc_cage.sdf" "$PX4_DIR/Tools/simulation/gz/worlds/erc_cage.sdf"
cp -r "$REPO_DIR/textures/"* "$PX4_DIR/Tools/simulation/gz/worlds/media/textures/" 2>/dev/null || true
echo "[OK] Installed ERC world/assets into PX4."
