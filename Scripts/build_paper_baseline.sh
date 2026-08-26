#!/usr/bin/env bash
# Build the minimal Noetic paper baseline and Ground compatibility overlay.
set -euo pipefail
# shellcheck disable=SC1090,SC1091

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
source /opt/ros/noetic/setup.bash

build_space() {
  local source_space="$1"
  local build_name="$2"
  catkin_make --source "${source_space}" --build "${REPO_ROOT}/build/${build_name}" \
    -DCATKIN_ENABLE_TESTING=OFF -DPYTHON_EXECUTABLE=/usr/bin/python3
}

build_space "${REPO_ROOT}/Modules/common" common
build_space "${REPO_ROOT}/Simulator/realsense_gazebo_plugin" realsense_gazebo_plugin
build_space "${REPO_ROOT}/Simulator/gazebo_simulator" prometheus_gazebo
build_space "${REPO_ROOT}/Modules/uav_control" uav_control
for package in brick_aerial_perception aerial_ground_bridge \
    ground_aerial_benchmark aerial_traversability task_aware_approach \
    system_baseline_freeze paper_benchmark; do
  build_space "${REPO_ROOT}/Modules/${package}" "${package}"
done

export PYTHONPATH="${REPO_ROOT}/Modules/aerial_ground_bridge/src:${PYTHONPATH:-}"
python3 "${REPO_ROOT}/Modules/aerial_ground_bridge/scripts/prepare_ground_noetic_overlay.py" \
  --config "${REPO_ROOT}/Modules/system_baseline_freeze/config/ground_overlay.yaml" \
  --overlay "${REPO_ROOT}/build/system_baseline_ground_noetic_overlay" \
  --bunker-mobile-manipulation-plugin \
    "${REPO_ROOT}/Modules/system_baseline_freeze/compat/noetic/physical_planar_handoff_plugin.cpp" \
  --clean-build --build

printf 'Paper baseline build complete. Source %s/devel/setup.bash\n' "${REPO_ROOT}"
