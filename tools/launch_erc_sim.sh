#!/usr/bin/env bash
set -euo pipefail
PX4_DIR="${PX4_DIR:-/root/PX4-Autopilot-v116}"

pkill -9 -f px4 || true
pkill -9 -f "gz sim" || true
pkill -9 -f gz-sim || true
pkill -9 -f gzserver || true
pkill -9 -f gzclient || true
killall -9 px4 gz gzserver gzclient ruby 2>/dev/null || true
sleep 2

cd "$PX4_DIR"
PX4_GZ_WORLD=erc_cage make px4_sitl gz_x500_mono_cam_down
