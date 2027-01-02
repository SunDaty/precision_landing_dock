#!/usr/bin/env bash
# CLI launcher for headless N-trial Gazebo + SITL auto-test & statistical evaluation.
# Example:
#   ./precision_landing_sim/scripts/run_controller_autotest.sh --controller cpp_mpc_v1 --trials 10 --wind-preset B4
#   ./precision_landing_sim/scripts/run_controller_autotest.sh --controller cpp_mpc_v1,cpp_precland_v1 --trials 10 --seed 42
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
unset QT_QPA_PLATFORM_PLUGIN_PATH QT_QPA_FONTDIR
export PYTHONPATH="${REPO_ROOT}${PYTHONPATH:+:${PYTHONPATH}}"

exec /usr/bin/python3 -W "ignore:Unable to import Axes3D:UserWarning" \
  -m precision_landing_sim.tools.gui.batch_evaluator "$@"
