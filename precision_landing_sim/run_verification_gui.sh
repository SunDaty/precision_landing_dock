#!/usr/bin/env bash
# Zero-flag launcher for the minimalist PyQt5 + Gazebo Harmonic Verification GUI.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Clean OpenCV bundled Qt paths before launching PyQt5
unset QT_QPA_PLATFORM_PLUGIN_PATH QT_QPA_FONTDIR

exec /usr/bin/python3 -W "ignore:Unable to import Axes3D:UserWarning" "${SCRIPT_DIR}/tools/gui/verification_gui.py" "$@"
