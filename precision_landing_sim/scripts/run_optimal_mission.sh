#!/usr/bin/env bash
# Zero-flag live launcher for the combined optimal precision landing mission:
#   H-pad (0, 0) -> takeoff 2.5 m -> transit -> Output 1 (7-tag MIP_36h12 SQPNP)
#   -> Output 2 (86 mm / 42 deg PTFE dock + optimal speeds + h_cut=0.04 m cutoff).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

exec /usr/bin/python3 "${SCRIPT_DIR}/tools/validation/run_optimal_h_to_dock_mission.py" --gui --hud "$@"
