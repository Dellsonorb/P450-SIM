#!/usr/bin/env bash
# Execute one fixed three-view P450 + frozen Ground E2E trial.
# shellcheck disable=SC1090,SC1091
set -euo pipefail

PACKAGE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO_ROOT="$(cd "${PACKAGE_ROOT}/../.." && pwd)"
GROUND_AUTHORITY="${P450_GROUND_AUTHORITY:-${REPO_ROOT}/.external/ground-authority}"
GROUND_AUTHORITY_COMMIT="72bea5be3a5d7944ee7413ca2bdcdab51baf6400"
GROUND_FEATURE="${P450_GROUND_M32_SOURCE:-${REPO_ROOT}/.external/ground-m32-source}"
GROUND_FEATURE_COMMIT="f452de316a11abd9259ce1139b37d7edc1625e31"
PX4_ROOT="${P450_PX4_ROOT:-${REPO_ROOT}/.external/px4}"
PROMETHEUS_ROOT="${P450_PROMETHEUS_ROOT:-${REPO_ROOT}}"
P450_BASE_DEVEL="${P450_SENSOR_OVERLAY_DEVEL:-${REPO_ROOT}/devel}"
P450_LEGACY_MODULES="${P450_LEGACY_MODULES:-${REPO_ROOT}/Modules}"
OVERLAY_ROOT="${P450_GROUND_OVERLAY_ROOT:-${REPO_ROOT}/build/m32_ground_noetic_overlay}"
OVERLAY_CONFIG="${REPO_ROOT}/Modules/ground_aerial_benchmark/config/m32_ground_overlay.yaml"
MATRIX="${PACKAGE_ROOT}/config/m5_step3_smoke_scenarios.yaml"
M5_STEP2_COMMIT="119926c8"
SYSTEM_PATH="/opt/ros/noetic/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
SCENARIO_ID=""
RUN_ROOT=""
GUI="false"

filter_colon_path() {
  local input="$1"; shift
  local -a entries=() filtered=()
  local entry excluded_path is_excluded
  IFS=: read -r -a entries <<< "${input}"
  for entry in "${entries[@]}"; do
    is_excluded=false
    for excluded_path in "$@"; do
      [[ "${entry}" == "${excluded_path}" ]] && is_excluded=true && break
    done
    [[ "${is_excluded}" == true ]] || filtered+=("${entry}")
  done
  (IFS=:; printf '%s' "${filtered[*]}")
}

package_source_sha256() {
  python3 - "$1" <<'PY'
import hashlib, pathlib, sys
root = pathlib.Path(sys.argv[1])
digest = hashlib.sha256()
for path in sorted(item for item in root.rglob("*") if item.is_file()):
    relative = path.relative_to(root)
    if relative.parts[:2] == ("docs", "results") or \
            "__pycache__" in relative.parts or path.suffix in (".pyc", ".pyo"):
        continue
    digest.update(str(relative).encode()); digest.update(b"\0")
    digest.update(path.read_bytes()); digest.update(b"\0")
print(digest.hexdigest())
PY
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --scenario-id) SCENARIO_ID="$2"; shift 2 ;;
    --run-dir) RUN_ROOT="$2"; shift 2 ;;
    --gui=true|--gui=false) GUI="${1#*=}"; shift ;;
    *) printf 'unknown argument: %s\n' "$1" >&2; exit 2 ;;
  esac
done

test -n "${SCENARIO_ID}"
test -n "${RUN_ROOT}"
test -f "${MATRIX}"
test "$(git -C "${GROUND_AUTHORITY}" rev-parse HEAD)" = "${GROUND_AUTHORITY_COMMIT}"
test -z "$(git -C "${GROUND_AUTHORITY}" status --porcelain=v1 --untracked-files=all)"
test "$(git -C "${GROUND_FEATURE}" rev-parse HEAD)" = "${GROUND_FEATURE_COMMIT}"
test -z "$(git -C "${GROUND_FEATURE}" status --porcelain=v1 --untracked-files=all)"
test -z "$(git -C "${REPO_ROOT}" status --porcelain=v1 --untracked-files=all)"
git -C "${REPO_ROOT}" diff --quiet "${M5_STEP2_COMMIT}..HEAD" -- \
  Modules/task_aware_approach/config/task_aware_approach.yaml \
  Modules/task_aware_approach/config/m5_task_aware.yaml \
  Modules/task_aware_approach/src/task_aware_approach/aerial_evidence.py \
  Modules/task_aware_approach/scripts/task_aware_approach_node.py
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
mkdir -p "${RUN_ROOT}/plugin"
PLUGIN_SOURCE="${PACKAGE_ROOT}/src/m5_aerial_sensor_quiescer.cpp"
PLUGIN_BINARY="${RUN_ROOT}/plugin/libm5_aerial_sensor_quiescer.so"
read -r -a PLUGIN_BUILD_FLAGS <<< \
  "$(pkg-config --cflags --libs gazebo roscpp)"
g++ -shared -fPIC -std=c++17 "${PLUGIN_SOURCE}" -o "${PLUGIN_BINARY}" \
  "${PLUGIN_BUILD_FLAGS[@]}"
export PYTHONPATH="${PACKAGE_ROOT}/src:${REPO_ROOT}/Modules/aerial_traversability/src:${REPO_ROOT}/Modules/ground_aerial_benchmark/src:${REPO_ROOT}/Modules/aerial_ground_bridge/src:${REPO_ROOT}/Modules/brick_aerial_perception/src:${PYTHONPATH:-}"
export GAZEBO_PLUGIN_PATH="${RUN_ROOT}/plugin:${OVERLAY_ROOT}/devel/lib:${GAZEBO_PLUGIN_PATH:-}"
export ROS_PACKAGE_PATH="${PACKAGE_ROOT}:${REPO_ROOT}/Modules/aerial_traversability:${REPO_ROOT}/Modules/ground_aerial_benchmark:${REPO_ROOT}/Modules/aerial_ground_bridge:${REPO_ROOT}/Modules/brick_aerial_perception:${REPO_ROOT}/Simulator/gazebo_simulator:${REPO_ROOT}/Modules/uav_control:${REPO_ROOT}/Modules:${PX4_ROOT}:${PX4_ROOT}/Tools/sitl_gazebo:${ROS_PACKAGE_PATH}"
ROS_PACKAGE_PATH="$(filter_colon_path "${ROS_PACKAGE_PATH}" \
  "${P450_LEGACY_MODULES}/task_aware_approach" \
  "${P450_LEGACY_MODULES}/aerial_traversability" \
  "${P450_LEGACY_MODULES}/ground_aerial_benchmark" \
  "${P450_LEGACY_MODULES}/aerial_ground_bridge" \
  "${P450_LEGACY_MODULES}/brick_aerial_perception" \
  "${P450_LEGACY_MODULES}/uav_control")"
CMAKE_PREFIX_PATH="$(filter_colon_path "${CMAKE_PREFIX_PATH}" "${P450_BASE_DEVEL}")"
export ROS_PACKAGE_PATH CMAKE_PREFIX_PATH
export GAZEBO_MODEL_PATH="${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/uav_models:${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/ugv_models:${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/sensor_models:${GAZEBO_MODEL_PATH:-}"
export DISPLAY="${DISPLAY:-:0}"
rospack profile >/dev/null
test "$(rospack find task_aware_approach)" = "${PACKAGE_ROOT}"
test "$(rospack find aerial_traversability)" = \
  "${REPO_ROOT}/Modules/aerial_traversability"
test "$(rospack find ground_aerial_benchmark)" = \
  "${REPO_ROOT}/Modules/ground_aerial_benchmark"
VIEWPOINT_ENTRYPOINT="$(python3 - <<'PY'
import roslib.packages
paths = roslib.packages.find_node(
    'brick_aerial_perception',
    'aerial_viewpoint_mission_multiview.py')
print(paths[0] if paths else '')
PY
)"
test "${VIEWPOINT_ENTRYPOINT}" = \
  "${REPO_ROOT}/Modules/brick_aerial_perception/scripts/aerial_viewpoint_mission_multiview.py"
APPROACH_ENTRYPOINT="$(python3 - <<'PY'
import roslib.packages
paths = roslib.packages.find_node(
    'task_aware_approach',
    'task_aware_approach_multiview_node.py')
print(paths[0] if paths else '')
PY
)"
test "${APPROACH_ENTRYPOINT}" = \
  "${PACKAGE_ROOT}/scripts/task_aware_approach_multiview_node.py"
roslaunch --files task_aware_approach m5_step3_ground_downstream.launch >/dev/null

python3 "${PACKAGE_ROOT}/scripts/render_m5_step3_trial_inputs.py" \
  --matrix "${MATRIX}" --scenario-id "${SCENARIO_ID}" \
  --output "${RUN_ROOT}" >"${RUN_ROOT}/render.json"

mapfile -t VALUES < <(python3 - "${RUN_ROOT}/scenario.yaml" <<'PY'
import sys, yaml
document = yaml.safe_load(open(sys.argv[1], encoding="utf-8"))
for value in document["brick_pose"]:
    print(value)
PY
)
BRICK_X="${VALUES[0]}"; BRICK_Y="${VALUES[1]}"
BRICK_Z="${VALUES[2]}"; BRICK_YAW="${VALUES[3]}"

GIT_HEAD="$(git -C "${REPO_ROOT}" rev-parse HEAD)"
TASK_PACKAGE_TREE="$(git -C "${REPO_ROOT}" rev-parse HEAD:Modules/task_aware_approach)"
M5_MAPPER_TREE="$(git -C "${REPO_ROOT}" rev-parse HEAD:Modules/aerial_traversability)"
M1_PACKAGE_TREE="$(git -C "${REPO_ROOT}" rev-parse HEAD:Modules/brick_aerial_perception)"
M3_PACKAGE_TREE="$(git -C "${REPO_ROOT}" rev-parse HEAD:Modules/ground_aerial_benchmark)"
M2_PACKAGE_TREE="$(git -C "${REPO_ROOT}" rev-parse HEAD:Modules/aerial_ground_bridge)"
GROUND_SOURCE_SHA256="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["ground_source_sha256"])' "${RUN_ROOT}/overlay-manifest.json")"
SCENARIO_HASH="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["scenario_hash"])' "${RUN_ROOT}/render.json")"
MATRIX_SHA256="$(sha256sum "${MATRIX}" | awk '{print $1}')"
VIEWPOINT_SHA256="$(sha256sum "${RUN_ROOT}/viewpoint.yaml" | awk '{print $1}')"
PACKAGE_SOURCE_SHA256="$(package_source_sha256 "${PACKAGE_ROOT}")"
M5_MAPPER_SOURCE_SHA256="$(package_source_sha256 "${REPO_ROOT}/Modules/aerial_traversability")"
M1_SOURCE_SHA256="$(package_source_sha256 "${REPO_ROOT}/Modules/brick_aerial_perception")"
PLUGIN_SOURCE_SHA256="$(sha256sum "${PLUGIN_SOURCE}" | awk '{print $1}')"
PLUGIN_BINARY_SHA256="$(sha256sum "${PLUGIN_BINARY}" | awk '{print $1}')"
DOWNSTREAM_SOURCE_HASH="$(printf '%s\n%s\n%s\n%s\n' \
  "${GROUND_SOURCE_SHA256}" "${M2_PACKAGE_TREE}" "${M3_PACKAGE_TREE}" \
  "${TASK_PACKAGE_TREE}" | sha256sum | awk '{print $1}')"
PX4_GIT_HEAD="$(git -C "${PX4_ROOT}" rev-parse HEAD)"
GAZEBO_VERSION="$(dpkg-query -W -f='${Version}' gazebo11)"
MOVEIT_VERSION="$(dpkg-query -W -f='${Version}' ros-noetic-moveit)"
UBUNTU_RELEASE="$(. /etc/os-release; printf '%s' "${VERSION_ID}")"
DOCKER_IMAGE_ID="$(docker image inspect prometheus-p450:noetic-m1 --format '{{.Id}}' 2>/dev/null || true)"
LAUNCH_COMMAND="roslaunch task_aware_approach m5_step3_trial.launch world:=${RUN_ROOT}/world.sdf scenario_file:=${RUN_ROOT}/scenario.yaml"

python3 - "${RUN_ROOT}/provenance.json" <<PY
import json, sys
payload = {
  "scenario_id": "${SCENARIO_ID}", "scenario_hash": "${SCENARIO_HASH}",
  "matrix_path": "${MATRIX}", "matrix_sha256": "${MATRIX_SHA256}",
  "viewpoint_sha256": "${VIEWPOINT_SHA256}", "git_head": "${GIT_HEAD}",
  "package_tree": "${TASK_PACKAGE_TREE}",
  "package_source_sha256": "${PACKAGE_SOURCE_SHA256}",
  "m5_step2_frozen_commit": "${M5_STEP2_COMMIT}",
  "m5_mapper_tree": "${M5_MAPPER_TREE}",
  "m5_mapper_source_sha256": "${M5_MAPPER_SOURCE_SHA256}",
  "m1_package_tree": "${M1_PACKAGE_TREE}",
  "m1_source_sha256": "${M1_SOURCE_SHA256}",
  "sensor_quiescer_source_sha256": "${PLUGIN_SOURCE_SHA256}",
  "sensor_quiescer_binary_sha256": "${PLUGIN_BINARY_SHA256}",
  "m3_package_tree": "${M3_PACKAGE_TREE}", "m2_package_tree": "${M2_PACKAGE_TREE}",
  "ground_authority_commit": "${GROUND_AUTHORITY_COMMIT}",
  "ground_commit": "${GROUND_FEATURE_COMMIT}",
  "ground_source_sha256": "${GROUND_SOURCE_SHA256}",
  "downstream_source_hash": "${DOWNSTREAM_SOURCE_HASH}",
  "ground_clean_at_launch": True, "repo_clean_at_launch": True,
  "px4_git_head": "${PX4_GIT_HEAD}", "docker_image_id": "${DOCKER_IMAGE_ID}",
  "ros_distro": "${ROS_DISTRO}", "ubuntu_release": "${UBUNTU_RELEASE}",
  "gazebo_version": "${GAZEBO_VERSION}", "moveit_version": "${MOVEIT_VERSION}",
  "launch_command": "${LAUNCH_COMMAND}",
}
with open(sys.argv[1], "w", encoding="utf-8") as stream:
    json.dump(payload, stream, indent=2, sort_keys=True); stream.write("\n")
PY

set +e
timeout --signal=INT --kill-after=25s 480s \
  roslaunch task_aware_approach m5_step3_trial.launch \
    gui:="${GUI}" world:="${RUN_ROOT}/world.sdf" \
    scenario_file:="${RUN_ROOT}/scenario.yaml" \
    aerial_scenario_file:="${RUN_ROOT}/aerial-scenario.yaml" \
    viewpoint_file:="${RUN_ROOT}/viewpoint.yaml" \
    result_file:="${RUN_ROOT}/result.json" \
    diagnostic_file:="${RUN_ROOT}/m32-diagnostics.json" \
    m4_audit_file:="${RUN_ROOT}/m4-audit.json" \
    m5_audit_file:="${RUN_ROOT}/m5-audit.json" \
    provenance_file:="${RUN_ROOT}/provenance.json" \
    brick_x:="${BRICK_X}" brick_y:="${BRICK_Y}" \
    brick_z:="${BRICK_Z}" brick_yaw:="${BRICK_YAW}" \
  >"${RUN_ROOT}/runtime.log" 2>&1
LAUNCH_EXIT_CODE="$?"
set -e

set +e
python3 "${PACKAGE_ROOT}/scripts/write_m5_step3_manifest.py" \
  --run-dir "${RUN_ROOT}" --scenario-id "${SCENARIO_ID}" \
  --launch-exit-code "${LAUNCH_EXIT_CODE}" \
  >"${RUN_ROOT}/manifest.stdout.json"
MANIFEST_EXIT_CODE="$?"
set -e
printf '%s\n' "${RUN_ROOT}"
exit "${MANIFEST_EXIT_CODE}"
