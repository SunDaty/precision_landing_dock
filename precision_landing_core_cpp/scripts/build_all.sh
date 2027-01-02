#!/usr/bin/env bash
# Unified build script for precision_landing_core_cpp and all controller versions.
# Usage:
#   ./precision_landing_core_cpp/scripts/build_all.sh             # Sim build (ENABLE_GZ_CAMERA=ON) + ctest + GUI standalone builds
#   ./precision_landing_core_cpp/scripts/build_all.sh --hardware  # Real-hardware check (ENABLE_GZ_CAMERA=OFF, 0 libgz-* check)
set -euo pipefail

CORE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODE="${1:-sim}"

if [[ "${MODE}" == "--hardware" || "${MODE}" == "hardware" ]]; then
  HW_BUILD="/tmp/xb_cpp_hardware_build"
  echo "=== [1/3] Hardware Build (ENABLE_GZ_CAMERA=OFF) -> ${HW_BUILD} ==="
  rm -rf "${HW_BUILD}"
  cmake -S "${CORE_DIR}" -B "${HW_BUILD}" -DENABLE_GZ_CAMERA=OFF -DBUILD_TESTS=ON
  cmake --build "${HW_BUILD}" -j
  echo "=== [2/3] Running CTest (Hardware Build) ==="
  ctest --test-dir "${HW_BUILD}" --output-on-failure
  echo "=== [3/3] Checking Zero Gazebo Library Linkage (ldd) ==="
  if ldd "${HW_BUILD}/versions/cpp_mpc_v1/xb_ctrl_cpp_mpc_v1" \
         "${HW_BUILD}/versions/cpp_precland_v1/xb_ctrl_precland_v1" | grep -iE 'libgz|ignition'; then
    echo "ERROR: Found Gazebo/Ignition libraries linked into hardware binaries!"
    exit 1
  fi
  echo "NO_GZ_LIBS_OK"
  exit 0
fi

echo "=== [1/3] Superbuild (ENABLE_GZ_CAMERA=ON) ==="
cmake -S "${CORE_DIR}" -B "${CORE_DIR}/build" -DENABLE_GZ_CAMERA=ON -DBUILD_TESTS=ON
cmake --build "${CORE_DIR}/build" -j

echo "=== [2/3] Running CTest ==="
ctest --test-dir "${CORE_DIR}/build" --output-on-failure

echo "=== [3/3] Standalone Version Builds (for Tab 3 GUI) ==="
for vdir in "${CORE_DIR}/versions/"*/; do
  if [[ -f "${vdir}/CMakeLists.txt" && -f "${vdir}/controller_meta.json" ]]; then
    vname="$(basename "${vdir}")"
    echo "--- Building ${vname} ---"
    cmake -S "${vdir}" -B "${vdir}/build" \
      -DENABLE_GZ_CAMERA=ON \
      -DXB_CORE_ROOT="${CORE_DIR}"
    cmake --build "${vdir}/build" -j
  fi
done
echo "BUILD_ALL_OK"
