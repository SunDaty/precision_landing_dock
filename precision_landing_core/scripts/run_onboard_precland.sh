#!/usr/bin/env bash
# Launcher for hardware-agnostic ArduPilot Precision Landing core (real hardware or bench-test).
set -euo pipefail

CORE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO_ROOT="$(cd "${CORE_ROOT}/.." && pwd)"

export PYTHONPATH="${CORE_ROOT}/src:${REPO_ROOT}${PYTHONPATH:+:${PYTHONPATH}}"

exec /usr/bin/python3 -m precision_landing_core.apps.run_onboard_precland "$@"
