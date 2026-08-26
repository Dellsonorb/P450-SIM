#!/usr/bin/env bash
# All compatibility changes live in generated overlays below.
# shellcheck disable=SC1090,SC1091
set -euo pipefail

PACKAGE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO_ROOT="$(cd "${PACKAGE_ROOT}/../.." && pwd)"
GROUND_ROOT="${P450_GROUND_AUTHORITY:-${REPO_ROOT}/.external/ground-authority}"
GROUND_COMMIT="72bea5be3a5d7944ee7413ca2bdcdab51baf6400"
PX4_ROOT="${P450_PX4_ROOT:-${REPO_ROOT}/.external/px4}"
PROMETHEUS_ROOT="${P450_PROMETHEUS_ROOT:-${REPO_ROOT}}"
OVERLAY_ROOT="${REPO_ROOT}/build/m2_ground_complete_noetic_overlay"
OVERLAY_CONFIG="${PACKAGE_ROOT}/config/ground_complete_overlay.yaml"
RUN_ID="${M2_STEP3_RUN_ID:-$(date +%Y%m%d_%H%M%S)}"
RUN_PARENT="${M2_STEP3_RUN_PARENT:-${PACKAGE_ROOT}/docs/results/m2_step3_complete}"
RUN_ROOT="${RUN_PARENT}/${RUN_ID}"
GUI="${M2_STEP3_GUI:-false}"
SCENARIO_SOURCE="${M2_STEP3_SCENARIO_FILE:-${PACKAGE_ROOT}/config/m2_step3_scenario.yaml}"
VIEWPOINT_SOURCE="${M2_STEP3_VIEWPOINT_FILE:-${PACKAGE_ROOT}/config/m2_step3_viewpoint.yaml}"
TIMEOUT_SOURCE="${PACKAGE_ROOT}/config/m2_step3_timeouts.yaml"
MOBILE_MANIPULATION_PLUGIN="${PACKAGE_ROOT}/compat/noetic/bunker_planar_drive_plugin.cpp"
SYSTEM_RUNTIME_PATH="/opt/ros/noetic/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --gui=true|--gui=false)
      GUI="${1#*=}"
      shift
      ;;
    --run-id)
      test $# -ge 2
      RUN_ID="$2"
      RUN_ROOT="${RUN_PARENT}/${RUN_ID}"
      shift 2
      ;;
    --scenario)
      test $# -ge 2
      SCENARIO_SOURCE="$2"
      shift 2
      ;;
    --viewpoint)
      test $# -ge 2
      VIEWPOINT_SOURCE="$2"
      shift 2
      ;;
    *)
      printf 'unknown argument: %s\n' "$1" >&2
      exit 2
      ;;
  esac
done

test "$(git -C "${GROUND_ROOT}" rev-parse HEAD)" = "${GROUND_COMMIT}"
test -z "$(git -C "${GROUND_ROOT}" status --porcelain=v1 --untracked-files=all)"
test -z "$(git -C "${REPO_ROOT}" status --porcelain=v1 --untracked-files=all)"
test ! -e "${RUN_ROOT}"
test -f "${SCENARIO_SOURCE}"
test -f "${VIEWPOINT_SOURCE}"
mkdir -p "${RUN_ROOT}"
cp "${SCENARIO_SOURCE}" "${RUN_ROOT}/scenario.yaml"
cp "${VIEWPOINT_SOURCE}" "${RUN_ROOT}/viewpoint.yaml"
cp "${TIMEOUT_SOURCE}" "${RUN_ROOT}/timeouts.yaml"

export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="${PACKAGE_ROOT}/src:${REPO_ROOT}/Modules/brick_aerial_perception/src${PYTHONPATH:+:${PYTHONPATH}}"
export PATH="${SYSTEM_RUNTIME_PATH}"
unset CONDA_PREFIX CONDA_DEFAULT_ENV PYTHONHOME
source /opt/ros/noetic/setup.bash
source "${PROMETHEUS_ROOT}/devel/setup.bash" --extend

python3 "${PACKAGE_ROOT}/scripts/prepare_ground_noetic_overlay.py" \
  --config "${OVERLAY_CONFIG}" \
  --overlay "${OVERLAY_ROOT}" \
  --bunker-mobile-manipulation-plugin "${MOBILE_MANIPULATION_PLUGIN}" \
  --clean-build --build >"${RUN_ROOT}/overlay-build.log" 2>&1
cp "${OVERLAY_ROOT}/manifest.json" "${RUN_ROOT}/overlay-manifest.json"
source "${OVERLAY_ROOT}/devel/setup.bash" --extend
source "${PX4_ROOT}/Tools/setup_gazebo.bash" \
  "${PX4_ROOT}" "${PX4_ROOT}/build/amovlab_sitl_default" >/dev/null
test -f "${OVERLAY_ROOT}/devel/lib/libm2_bunker_mobile_manipulation_plugin.so"
export GAZEBO_PLUGIN_PATH="${OVERLAY_ROOT}/devel/lib:${GAZEBO_PLUGIN_PATH:-}"

# Every ROS Python node must use Ubuntu's Python 3.  The interactive host has
# Miniconda first in PATH; its private libffi is ABI-incompatible with Focal's
# cv_bridge/p11-kit dependency chain.
export PATH="${SYSTEM_RUNTIME_PATH}"
unset CONDA_PREFIX CONDA_DEFAULT_ENV PYTHONHOME

export ROS_PACKAGE_PATH="${REPO_ROOT}/Modules/brick_aerial_perception:${REPO_ROOT}/Simulator/gazebo_simulator:${REPO_ROOT}/Modules/uav_control:${REPO_ROOT}/Modules:${PX4_ROOT}:${PX4_ROOT}/Tools/sitl_gazebo:${ROS_PACKAGE_PATH}"
export GAZEBO_MODEL_PATH="${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/uav_models:${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/ugv_models:${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/sensor_models:${GAZEBO_MODEL_PATH:-}"
export DISPLAY="${DISPLAY:-:0}"

mapfile -t SCENARIO_VALUES < <(python3 - "${RUN_ROOT}/scenario.yaml" <<'PY'
import sys, yaml
document = yaml.safe_load(open(sys.argv[1], encoding="utf-8"))
for value in document["brick_pose"]:
    print(value)
for value in document["p450_initial"]:
    print(value)
PY
)
BRICK_X="${SCENARIO_VALUES[0]}"
BRICK_Y="${SCENARIO_VALUES[1]}"
BRICK_Z="${SCENARIO_VALUES[2]}"
BRICK_YAW="${SCENARIO_VALUES[3]}"
P450_X="${SCENARIO_VALUES[4]}"
P450_Y="${SCENARIO_VALUES[5]}"
P450_Z="${SCENARIO_VALUES[6]}"
P450_YAW="${SCENARIO_VALUES[7]}"

M2_GIT_HEAD="$(git -C "${REPO_ROOT}" rev-parse HEAD)"
M2_PACKAGE_TREE="$(git -C "${REPO_ROOT}" rev-parse HEAD:Modules/aerial_ground_bridge)"
M1_PACKAGE_TREE="$(git -C "${REPO_ROOT}" rev-parse HEAD:Modules/brick_aerial_perception)"
GROUND_SOURCE_SHA256="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["ground_source_sha256"])' "${RUN_ROOT}/overlay-manifest.json")"
OVERLAY_MANIFEST_SHA256="$(sha256sum "${RUN_ROOT}/overlay-manifest.json" | awk '{print $1}')"
SCENARIO_SHA256="$(sha256sum "${RUN_ROOT}/scenario.yaml" | awk '{print $1}')"
VIEWPOINT_SHA256="$(sha256sum "${RUN_ROOT}/viewpoint.yaml" | awk '{print $1}')"
TIMEOUT_SHA256="$(sha256sum "${RUN_ROOT}/timeouts.yaml" | awk '{print $1}')"
PX4_GIT_HEAD="$(git -C "${PX4_ROOT}" rev-parse HEAD)"
GAZEBO_VERSION="$(dpkg-query -W -f='${Version}' gazebo11)"
MOVEIT_VERSION="$(dpkg-query -W -f='${Version}' ros-noetic-moveit)"
UBUNTU_RELEASE="$(. /etc/os-release; printf '%s' "${VERSION_ID}")"
LAUNCH_COMMAND="roslaunch aerial_ground_bridge m2_step3_shared_world.launch gui:=${GUI} scenario_file:=${RUN_ROOT}/scenario.yaml viewpoint_file:=${RUN_ROOT}/viewpoint.yaml brick_x:=${BRICK_X} brick_y:=${BRICK_Y} brick_z:=${BRICK_Z} brick_yaw:=${BRICK_YAW} p450_initial_x:=${P450_X} p450_initial_y:=${P450_Y} p450_initial_z:=${P450_Z} p450_initial_yaw:=${P450_YAW} result_file:=${RUN_ROOT}/result.json provenance_file:=${RUN_ROOT}/provenance.json"

python3 - "${RUN_ROOT}/provenance.json" <<PY
import json, sys
payload = {
    "m2_git_head": "${M2_GIT_HEAD}",
    "m2_package_tree": "${M2_PACKAGE_TREE}",
    "m2_tracked_clean_at_launch": True,
    "m1_package_tree": "${M1_PACKAGE_TREE}",
    "ground_git_head": "${GROUND_COMMIT}",
    "ground_source_sha256": "${GROUND_SOURCE_SHA256}",
    "ground_clean_at_launch": True,
    "overlay_manifest_sha256": "${OVERLAY_MANIFEST_SHA256}",
    "scenario_sha256": "${SCENARIO_SHA256}",
    "viewpoint_sha256": "${VIEWPOINT_SHA256}",
    "timeout_config_sha256": "${TIMEOUT_SHA256}",
    "px4_git_head": "${PX4_GIT_HEAD}",
    "ros_distro": "${ROS_DISTRO}",
    "gazebo_debian_version": "${GAZEBO_VERSION}",
    "moveit_debian_version": "${MOVEIT_VERSION}",
    "ubuntu_release": "${UBUNTU_RELEASE}",
    "launch_command": "${LAUNCH_COMMAND}",
}
with open(sys.argv[1], "w", encoding="utf-8") as stream:
    json.dump(payload, stream, indent=2, sort_keys=True)
    stream.write("\n")
PY

set +e
timeout --signal=INT --kill-after=20s 460s \
  roslaunch aerial_ground_bridge m2_step3_shared_world.launch \
    gui:="${GUI}" \
    scenario_file:="${RUN_ROOT}/scenario.yaml" \
    viewpoint_file:="${RUN_ROOT}/viewpoint.yaml" \
    brick_x:="${BRICK_X}" brick_y:="${BRICK_Y}" \
    brick_z:="${BRICK_Z}" brick_yaw:="${BRICK_YAW}" \
    p450_initial_x:="${P450_X}" p450_initial_y:="${P450_Y}" \
    p450_initial_z:="${P450_Z}" p450_initial_yaw:="${P450_YAW}" \
    result_file:="${RUN_ROOT}/result.json" \
    provenance_file:="${RUN_ROOT}/provenance.json" \
  >"${RUN_ROOT}/runtime.log" 2>&1
LAUNCH_EXIT_CODE="$?"
set -e

python3 "${PACKAGE_ROOT}/scripts/write_m2_step3_manifest.py" \
  --run-dir "${RUN_ROOT}" --launch-exit-code "${LAUNCH_EXIT_CODE}" \
  >"${RUN_ROOT}/manifest.stdout.json"
printf '%s\n' "${RUN_ROOT}"
exit "${LAUNCH_EXIT_CODE}"
