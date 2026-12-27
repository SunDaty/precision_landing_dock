#!/usr/bin/env bash
# Single zero-flag launcher for the default precision_landing world in Gazebo Harmonic 8.15.0.
# Spawns xb_drone on the H landing pad at (0, 0, 0) and landing_dock_optimal at (3.0, 0, 0),
# with the live 2K downward camera panel (/xb_drone/camera/image) open automatically.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

export GZ_SIM_RESOURCE_PATH="${SCRIPT_DIR}/models${GZ_SIM_RESOURCE_PATH:+:${GZ_SIM_RESOURCE_PATH}}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="/home/nxd/ardupilot_gazebo/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:${GZ_SIM_SYSTEM_PLUGIN_PATH}}"

exec gz sim -r "${SCRIPT_DIR}/worlds/precision_landing.sdf"
