#!/usr/bin/env bash
# Execute one isolated mode of one immutable M4.1 paired scenario.
# shellcheck disable=SC1090,SC1091
set -euo pipefail

PACKAGE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO_ROOT="$(cd "${PACKAGE_ROOT}/../.." && pwd)"
GROUND_AUTHORITY="${P450_GROUND_AUTHORITY:-${REPO_ROOT}/.external/ground-authority}"
GROUND_AUTHORITY_COMMIT="72bea5be3a5d7944ee7413ca2bdcdab51baf6400"
GROUND_FEATURE="${P450_GROUND_M32_SOURCE:-${REPO_ROOT}/.external/ground-m32-source}"
GROUND_FEATURE_COMMIT="f452de316a11abd9259ce1139b37d7edc1625e31"
M4_ALGORITHM_GIT_HEAD="63b6a84206c4708092bff25bb3234a92d51c6c83"
FROZEN_PARAMETER_SHA256="f005184783af0e723eea4041bd5da29f55ff17a461a1b9fcdf365443c363c464"
PX4_ROOT="${P450_PX4_ROOT:-${REPO_ROOT}/.external/px4}"
PROMETHEUS_ROOT="${P450_PROMETHEUS_ROOT:-${REPO_ROOT}}"
P450_BASE_DEVEL="${P450_SENSOR_OVERLAY_DEVEL:-${REPO_ROOT}/devel}"
P450_LEGACY_MODULES="${P450_LEGACY_MODULES:-${REPO_ROOT}/Modules}"
OVERLAY_ROOT="${P450_GROUND_OVERLAY_ROOT:-${REPO_ROOT}/build/m32_ground_noetic_overlay}"
OVERLAY_CONFIG="${REPO_ROOT}/Modules/ground_aerial_benchmark/config/m32_ground_overlay.yaml"
MATRIX="${PACKAGE_ROOT}/config/m41_benefit_scenarios.yaml"
SYSTEM_PATH="/opt/ros/noetic/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
SCENARIO_ID=""
APPROACH_MODE=""
EXPECTATION=""
RUN_ROOT=""
GUI="false"

FROZEN_PATHS=(
  Modules/task_aware_approach/config/task_aware_approach.yaml
  Modules/task_aware_approach/launch/m4_ground_downstream.launch
  Modules/task_aware_approach/scripts/restamped_source_key_relay_node.py
  Modules/task_aware_approach/scripts/task_aware_approach_node.py
  Modules/task_aware_approach/src/task_aware_approach/feasibility.py
  Modules/task_aware_approach/src/task_aware_approach/model.py
  Modules/task_aware_approach/src/task_aware_approach/source_key_relay.py
)

filter_colon_path() {
  local input="$1"
  shift
  local -a entries=() filtered=()
  local entry excluded_path is_excluded
  IFS=: read -r -a entries <<< "${input}"
  for entry in "${entries[@]}"; do
    is_excluded=false
    for excluded_path in "$@"; do
      if [[ "${entry}" == "${excluded_path}" ]]; then
        is_excluded=true
        break
      fi
    done
    [[ "${is_excluded}" == true ]] || filtered+=("${entry}")
  done
  (IFS=:; printf '%s' "${filtered[*]}")
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --scenario-id) SCENARIO_ID="$2"; shift 2 ;;
    --approach-mode) APPROACH_MODE="$2"; shift 2 ;;
    --expectation) EXPECTATION="$2"; shift 2 ;;
    --run-dir) RUN_ROOT="$2"; shift 2 ;;
    --gui=true|--gui=false) GUI="${1#*=}"; shift ;;
    *) printf 'unknown argument: %s\n' "$1" >&2; exit 2 ;;
  esac
done

test -n "${SCENARIO_ID}"
[[ "${APPROACH_MODE}" = pose_only || "${APPROACH_MODE}" = task_aware ]]
[[ "${EXPECTATION}" = e2e_success || \
   "${EXPECTATION}" = baseline_approach_failure || \
   "${EXPECTATION}" = safe_reject ]]
test -n "${RUN_ROOT}"
test -f "${MATRIX}"
test "$(git -C "${GROUND_AUTHORITY}" rev-parse HEAD)" = \
  "${GROUND_AUTHORITY_COMMIT}"
test -z "$(git -C "${GROUND_AUTHORITY}" status --porcelain=v1 --untracked-files=all)"
test "$(git -C "${GROUND_FEATURE}" rev-parse HEAD)" = \
  "${GROUND_FEATURE_COMMIT}"
test -z "$(git -C "${GROUND_FEATURE}" status --porcelain=v1 --untracked-files=all)"
git -C "${REPO_ROOT}" merge-base --is-ancestor \
  "${M4_ALGORITHM_GIT_HEAD}" HEAD
git -C "${REPO_ROOT}" diff --quiet "${M4_ALGORITHM_GIT_HEAD}" -- \
  "${FROZEN_PATHS[@]}"
test "$(sha256sum "${PACKAGE_ROOT}/config/task_aware_approach.yaml" | awk '{print $1}')" = \
  "${FROZEN_PARAMETER_SHA256}"
test -z "$(git -C "${REPO_ROOT}" status --porcelain=v1 --untracked-files=all)"
test ! -e "${RUN_ROOT}"
mkdir -p "${RUN_ROOT}"
export ROS_HOME="${RUN_ROOT}/ros-home"
export ROS_LOG_DIR="${RUN_ROOT}/ros-log"
mkdir -p "${ROS_HOME}" "${ROS_LOG_DIR}"

export PATH="${SYSTEM_PATH}"
unset CONDA_PREFIX CONDA_DEFAULT_ENV PYTHONHOME PYTHONPATH
export PYTHONDONTWRITEBYTECODE=1
source /opt/ros/noetic/setup.bash
source "${PROMETHEUS_ROOT}/devel/setup.bash" --extend
source "${P450_BASE_DEVEL}/setup.bash" --extend
python3 "${REPO_ROOT}/Modules/ground_aerial_benchmark/scripts/verify_m32_overlay.py" \
  --config "${OVERLAY_CONFIG}" --overlay "${OVERLAY_ROOT}" \
  >"${RUN_ROOT}/overlay-verified.json"
cp "${OVERLAY_ROOT}/manifest.json" "${RUN_ROOT}/overlay-manifest.json"
source "${OVERLAY_ROOT}/devel/setup.bash" --extend
source "${PX4_ROOT}/Tools/setup_gazebo.bash" \
  "${PX4_ROOT}" "${PX4_ROOT}/build/amovlab_sitl_default" >/dev/null
export PYTHONPATH="${PACKAGE_ROOT}/src:${REPO_ROOT}/Modules/ground_aerial_benchmark/src:${REPO_ROOT}/Modules/aerial_ground_bridge/src:${REPO_ROOT}/Modules/brick_aerial_perception/src:${PYTHONPATH:-}"
export GAZEBO_PLUGIN_PATH="${OVERLAY_ROOT}/devel/lib:${GAZEBO_PLUGIN_PATH:-}"
export ROS_PACKAGE_PATH="${PACKAGE_ROOT}:${REPO_ROOT}/Modules/ground_aerial_benchmark:${REPO_ROOT}/Modules/aerial_ground_bridge:${REPO_ROOT}/Modules/brick_aerial_perception:${REPO_ROOT}/Simulator/gazebo_simulator:${REPO_ROOT}/Modules/uav_control:${REPO_ROOT}/Modules:${PX4_ROOT}:${PX4_ROOT}/Tools/sitl_gazebo:${ROS_PACKAGE_PATH}"
ROS_PACKAGE_PATH="$(filter_colon_path "${ROS_PACKAGE_PATH}" \
  "${P450_LEGACY_MODULES}/ground_aerial_benchmark" \
  "${P450_LEGACY_MODULES}/aerial_ground_bridge" \
  "${P450_LEGACY_MODULES}/brick_aerial_perception" \
  "${P450_LEGACY_MODULES}/uav_control")"
CMAKE_PREFIX_PATH="$(filter_colon_path "${CMAKE_PREFIX_PATH}" \
  "${P450_BASE_DEVEL}")"
export ROS_PACKAGE_PATH CMAKE_PREFIX_PATH
export GAZEBO_MODEL_PATH="${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/uav_models:${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/ugv_models:${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/sensor_models:${GAZEBO_MODEL_PATH:-}"
export DISPLAY="${DISPLAY:-:0}"
rospack profile >/dev/null
test "$(rospack find task_aware_approach)" = "${PACKAGE_ROOT}"
test "$(rospack find ground_aerial_benchmark)" = \
  "${REPO_ROOT}/Modules/ground_aerial_benchmark"
roslaunch --files task_aware_approach m41_trial.launch \
  m41_audit_file:="${RUN_ROOT}/preflight-audit.json" \
  diagnostic_file:="${RUN_ROOT}/preflight-diagnostics.json" \
  provenance_file:="${RUN_ROOT}/preflight-provenance.json" \
  result_file:="${RUN_ROOT}/preflight-result.json" \
  scenario_file:="${MATRIX}" aerial_scenario_file:="${MATRIX}" \
  viewpoint_file:="${MATRIX}" world:="${MATRIX}" \
  approach_mode:="${APPROACH_MODE}" \
  brick_x:=0.0 brick_y:=0.0 brick_z:=0.0 brick_yaw:=0.0 >/dev/null

python3 "${REPO_ROOT}/Modules/ground_aerial_benchmark/scripts/render_m32_trial_inputs.py" \
  --matrix "${MATRIX}" --scenario-id "${SCENARIO_ID}" \
  --output "${RUN_ROOT}" >"${RUN_ROOT}/render.json"

mapfile -t VALUES < <(python3 - "${MATRIX}" "${RUN_ROOT}/scenario.yaml" \
  "${SCENARIO_ID}" "${APPROACH_MODE}" <<'PY'
import sys, yaml
matrix = yaml.safe_load(open(sys.argv[1], encoding="utf-8"))
scenario = yaml.safe_load(open(sys.argv[2], encoding="utf-8"))
scenario_id, mode = sys.argv[3], sys.argv[4]
print(matrix["roles"][scenario_id])
print(matrix["expectations"][scenario_id][mode])
for value in scenario["brick_pose"]:
    print(value)
PY
)
SCENARIO_ROLE="${VALUES[0]}"
test "${VALUES[1]}" = "${EXPECTATION}"
BRICK_X="${VALUES[2]}"; BRICK_Y="${VALUES[3]}"
BRICK_Z="${VALUES[4]}"; BRICK_YAW="${VALUES[5]}"

M41_GIT_HEAD="$(git -C "${REPO_ROOT}" rev-parse HEAD)"
M41_PACKAGE_TREE="$(git -C "${REPO_ROOT}" rev-parse HEAD:Modules/task_aware_approach)"
M3_PACKAGE_TREE="$(git -C "${REPO_ROOT}" rev-parse HEAD:Modules/ground_aerial_benchmark)"
M2_PACKAGE_TREE="$(git -C "${REPO_ROOT}" rev-parse HEAD:Modules/aerial_ground_bridge)"
M1_PACKAGE_TREE="$(git -C "${REPO_ROOT}" rev-parse HEAD:Modules/brick_aerial_perception)"
UAV_PACKAGE_TREE="$(git -C "${REPO_ROOT}" rev-parse HEAD:Modules/uav_control)"
SIMULATOR_TREE="$(git -C "${REPO_ROOT}" rev-parse HEAD:Simulator/gazebo_simulator)"
M4_ALGORITHM_SOURCE_HASH="$(git -C "${REPO_ROOT}" ls-tree -r \
  "${M4_ALGORITHM_GIT_HEAD}" -- "${FROZEN_PATHS[@]}" | sha256sum | awk '{print $1}')"
GROUND_SOURCE_SHA256="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["ground_source_sha256"])' "${RUN_ROOT}/overlay-manifest.json")"
SCENARIO_HASH="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["scenario_hash"])' "${RUN_ROOT}/render.json")"
MATRIX_SHA256="$(sha256sum "${MATRIX}" | awk '{print $1}')"
COMMON_DOWNSTREAM_SOURCE_HASH="$(printf '%s\n%s\n%s\n' \
  "${GROUND_SOURCE_SHA256}" "${M2_PACKAGE_TREE}" "${M3_PACKAGE_TREE}" | \
  sha256sum | awk '{print $1}')"
PX4_GIT_HEAD="$(git -C "${PX4_ROOT}" rev-parse HEAD)"
PROMETHEUS_GIT_HEAD="$(git -C "${PROMETHEUS_ROOT}" rev-parse HEAD)"
P450_SOURCE_HASH="$(printf '%s\n%s\n%s\n%s\n%s\n' \
  "${M1_PACKAGE_TREE}" "${UAV_PACKAGE_TREE}" "${SIMULATOR_TREE}" \
  "${PX4_GIT_HEAD}" "${PROMETHEUS_GIT_HEAD}" | sha256sum | awk '{print $1}')"
GAZEBO_VERSION="$(dpkg-query -W -f='${Version}' gazebo11)"
MOVEIT_VERSION="$(dpkg-query -W -f='${Version}' ros-noetic-moveit)"
UBUNTU_RELEASE="$(. /etc/os-release; printf '%s' "${VERSION_ID}")"
LAUNCH_COMMAND="roslaunch task_aware_approach m41_trial.launch approach_mode:=${APPROACH_MODE} world:=${RUN_ROOT}/world.sdf scenario_file:=${RUN_ROOT}/scenario.yaml aerial_scenario_file:=${RUN_ROOT}/aerial-scenario.yaml viewpoint_file:=${RUN_ROOT}/viewpoint.yaml"

python3 - "${RUN_ROOT}/provenance.json" <<PY
import json, sys
payload = {
    "strategy": "aerial", "scenario_id": "${SCENARIO_ID}",
    "scenario_role": "${SCENARIO_ROLE}",
    "approach_mode": "${APPROACH_MODE}", "expectation": "${EXPECTATION}",
    "scenario_hash": "${SCENARIO_HASH}",
    "matrix_path": "${MATRIX}", "matrix_sha256": "${MATRIX_SHA256}",
    "m41_git_head": "${M41_GIT_HEAD}",
    "m41_package_tree": "${M41_PACKAGE_TREE}",
    "m41_clean_at_launch": True,
    "m4_algorithm_git_head": "${M4_ALGORITHM_GIT_HEAD}",
    "m4_algorithm_source_hash": "${M4_ALGORITHM_SOURCE_HASH}",
    "frozen_parameter_sha256": "${FROZEN_PARAMETER_SHA256}",
    "m3_package_tree": "${M3_PACKAGE_TREE}",
    "m2_package_tree": "${M2_PACKAGE_TREE}",
    "ground_authority_commit": "${GROUND_AUTHORITY_COMMIT}",
    "ground_commit": "${GROUND_FEATURE_COMMIT}",
    "ground_source_sha256": "${GROUND_SOURCE_SHA256}",
    "ground_clean_at_launch": True,
    "downstream_source_hash": "${COMMON_DOWNSTREAM_SOURCE_HASH}",
    "common_downstream_source_hash": "${COMMON_DOWNSTREAM_SOURCE_HASH}",
    "p450_source_hash": "${P450_SOURCE_HASH}",
    "px4_git_head": "${PX4_GIT_HEAD}",
    "prometheus_git_head": "${PROMETHEUS_GIT_HEAD}",
    "ros_distro": "${ROS_DISTRO}", "ubuntu_release": "${UBUNTU_RELEASE}",
    "gazebo_version": "${GAZEBO_VERSION}",
    "moveit_version": "${MOVEIT_VERSION}",
    "launch_command": "${LAUNCH_COMMAND}",
}
with open(sys.argv[1], "w", encoding="utf-8") as stream:
    json.dump(payload, stream, indent=2, sort_keys=True); stream.write("\n")
PY

set +e
timeout --signal=INT --kill-after=20s 360s \
  roslaunch task_aware_approach m41_trial.launch \
    gui:="${GUI}" approach_mode:="${APPROACH_MODE}" \
    world:="${RUN_ROOT}/world.sdf" \
    scenario_file:="${RUN_ROOT}/scenario.yaml" \
    aerial_scenario_file:="${RUN_ROOT}/aerial-scenario.yaml" \
    viewpoint_file:="${RUN_ROOT}/viewpoint.yaml" \
    result_file:="${RUN_ROOT}/result.json" \
    diagnostic_file:="${RUN_ROOT}/m32-diagnostics.json" \
    m41_audit_file:="${RUN_ROOT}/m41-audit.json" \
    provenance_file:="${RUN_ROOT}/provenance.json" \
    brick_x:="${BRICK_X}" brick_y:="${BRICK_Y}" \
    brick_z:="${BRICK_Z}" brick_yaw:="${BRICK_YAW}" \
  >"${RUN_ROOT}/runtime.log" 2>&1
LAUNCH_EXIT_CODE="$?"
set -e

python3 "${PACKAGE_ROOT}/scripts/write_m41_manifest.py" \
  --run-dir "${RUN_ROOT}" --approach-mode "${APPROACH_MODE}" \
  --expectation "${EXPECTATION}" --launch-exit-code "${LAUNCH_EXIT_CODE}" \
  >"${RUN_ROOT}/manifest.stdout.json"
printf '%s\n' "${RUN_ROOT}"
