#!/usr/bin/env bash
# OUTPUT 2 Live Demo: Optimal PTFE Dock (86mm / 42deg), Flight Envelope & Active Cutoff
# Drops from +40 mm intentional lateral offset at v_z=-0.25 m/s -> cutoff at h=0.042 m
# -> passive self-centering straight into the slot with 0 us PWM wall-fight.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "================================================================="
echo "  OUTPUT 2 DEMO: Optimal PTFE Dock & Flight Envelope Dashboard"
echo "  +40mm Offset Drop -> h_cut=42mm -> Passive Self-Centering"
echo "  Gazebo 3D + OpenCV Flight Dashboard (Ctrl+C to stop)"
echo "================================================================="

exec /usr/bin/python3 -u "${SCRIPT_DIR}/tools/validation/run_demo_output2_dock_flight.py" --gui --hud "$@"
