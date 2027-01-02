#!/usr/bin/env bash
# OUTPUT 1 Live Demo: 7-Tag 3-Tier DICT_ARUCO_MIP_36h12 + 2K Vision (SOLVEPNP_SQPNP)
# Starts from H-pad (0, 0) -> staged holds at 2.8 m, 1.1 m, 0.40 m, and 0.08 m.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "================================================================="
echo "  OUTPUT 1 DEMO: ArUco 7-Tag 3-Tier (MIP_36h12) & 2K Vision HUD"
echo "  Gazebo 3D + OpenCV Tier-Color HUD (Ctrl+C to stop)"
echo "================================================================="

exec /usr/bin/python3 -u "${SCRIPT_DIR}/tools/validation/run_demo_output1_aruco.py" --gui --hud "$@"
