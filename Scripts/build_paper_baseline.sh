#!/usr/bin/env bash
# Build the minimal Noetic paper baseline and Ground compatibility overlay.
set -euo pipefail
# shellcheck disable=SC1090,SC1091

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
PX4_ROOT="${P450_PX4_ROOT:-${REPO_ROOT}/.external/px4}"
SYSTEM_PATH="/opt/ros/noetic/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
export PATH="${SYSTEM_PATH}"
unset CONDA_PREFIX CONDA_DEFAULT_ENV PYTHONHOME PYTHONPATH \
  CMAKE_PREFIX_PATH CMAKE_MODULE_PATH PKG_CONFIG_PATH LD_LIBRARY_PATH
source /opt/ros/noetic/setup.bash

if [[ ! -x "${PX4_ROOT}/build/amovlab_sitl_default/bin/px4" ]]; then
  test "$(git -C "${PX4_ROOT}" rev-parse HEAD)" = \
    "713814f4eea5990e49dd776a38a36ad53e171f60"
  make -C "${PX4_ROOT}" amovlab_sitl_default -j"$(nproc)"
fi

build_space() {
  local source_space="$1"
  local build_name="$2"
  catkin_make --source "${source_space}" --build "${REPO_ROOT}/build/${build_name}" \
    --force-cmake -DCATKIN_ENABLE_TESTING=OFF -DPYTHON_EXECUTABLE=/usr/bin/python3
  source "${REPO_ROOT}/devel/setup.bash" --extend
}

build_space "${REPO_ROOT}/Modules/common" common
build_space "${REPO_ROOT}/Simulator/realsense_gazebo_plugin" realsense_gazebo_plugin
build_space "${REPO_ROOT}/Simulator/gazebo_simulator" prometheus_gazebo
build_space "${REPO_ROOT}/Modules/uav_control" uav_control
for package in brick_aerial_perception aerial_ground_bridge aerial_traversability; do
  build_space "${REPO_ROOT}/Modules/${package}" "${package}"
done

export PYTHONPATH="${REPO_ROOT}/Modules/aerial_ground_bridge/src:${PYTHONPATH:-}"
python3 "${REPO_ROOT}/Modules/aerial_ground_bridge/scripts/prepare_ground_noetic_overlay.py" \
  --config "${REPO_ROOT}/Modules/system_baseline_freeze/config/ground_overlay.yaml" \
  --overlay "${REPO_ROOT}/build/system_baseline_ground_noetic_overlay" \
  --bunker-mobile-manipulation-plugin \
    "${REPO_ROOT}/Modules/system_baseline_freeze/compat/noetic/physical_planar_handoff_plugin.cpp" \
  --clean-build --build
source "${REPO_ROOT}/build/system_baseline_ground_noetic_overlay/devel/setup.bash" --extend

# These packages consume the frozen Ground overlay (notably bunker_navigation),
# so they must be configured only after that overlay has been built and sourced.
for package in ground_aerial_benchmark task_aware_approach \
    system_baseline_freeze; do
  build_space "${REPO_ROOT}/Modules/${package}" "${package}"
done
build_space "${REPO_ROOT}/Modules/baselines/irm_base_placement" \
  irm_base_placement
build_space "${REPO_ROOT}/Modules/paper_benchmark" paper_benchmark

printf 'Paper baseline build complete. Source %s/devel/setup.bash\n' "${REPO_ROOT}"
