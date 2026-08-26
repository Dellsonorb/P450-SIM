#!/usr/bin/env bash
# Execute one isolated P450-assisted M3.2 stabilization trial.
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
OVERLAY_ROOT="${REPO_ROOT}/build/m32_ground_noetic_overlay"
OVERLAY_CONFIG="${PACKAGE_ROOT}/config/m32_ground_overlay.yaml"
MOBILE_PLUGIN="${REPO_ROOT}/Modules/aerial_ground_bridge/compat/noetic/bunker_planar_drive_plugin.cpp"
MATRIX="${PACKAGE_ROOT}/config/m32_smoke_scenarios.yaml"
SYSTEM_PATH="/opt/ros/noetic/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
SCENARIO_ID=""
RUN_ROOT=""
GUI="false"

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
test ! -e "${RUN_ROOT}"
mkdir -p "${RUN_ROOT}"

export PATH="${SYSTEM_PATH}"
unset CONDA_PREFIX CONDA_DEFAULT_ENV PYTHONHOME PYTHONPATH
export PYTHONDONTWRITEBYTECODE=1
source /opt/ros/noetic/setup.bash
source "${PROMETHEUS_ROOT}/devel/setup.bash" --extend
source "${REPO_ROOT}/devel/setup.bash" --extend

if ! python3 "${PACKAGE_ROOT}/scripts/verify_m32_overlay.py" \
    --config "${OVERLAY_CONFIG}" --overlay "${OVERLAY_ROOT}" \
    >"${RUN_ROOT}/overlay-verify-before.json" 2>&1; then
  python3 "${REPO_ROOT}/Modules/aerial_ground_bridge/scripts/prepare_ground_noetic_overlay.py" \
    --config "${OVERLAY_CONFIG}" --overlay "${OVERLAY_ROOT}" \
    --bunker-mobile-manipulation-plugin "${MOBILE_PLUGIN}" \
    --clean-build --build >"${RUN_ROOT}/overlay-build.log" 2>&1
fi
python3 "${PACKAGE_ROOT}/scripts/verify_m32_overlay.py" \
  --config "${OVERLAY_CONFIG}" --overlay "${OVERLAY_ROOT}" \
  >"${RUN_ROOT}/overlay-verified.json"
cp "${OVERLAY_ROOT}/manifest.json" "${RUN_ROOT}/overlay-manifest.json"

source "${OVERLAY_ROOT}/devel/setup.bash" --extend
source "${PX4_ROOT}/Tools/setup_gazebo.bash" \
  "${PX4_ROOT}" "${PX4_ROOT}/build/amovlab_sitl_default" >/dev/null
export GAZEBO_PLUGIN_PATH="${OVERLAY_ROOT}/devel/lib:${GAZEBO_PLUGIN_PATH:-}"
export ROS_PACKAGE_PATH="${REPO_ROOT}/Modules/ground_aerial_benchmark:${REPO_ROOT}/Modules/brick_aerial_perception:${REPO_ROOT}/Simulator/gazebo_simulator:${REPO_ROOT}/Modules/uav_control:${REPO_ROOT}/Modules:${PX4_ROOT}:${PX4_ROOT}/Tools/sitl_gazebo:${ROS_PACKAGE_PATH}"
export GAZEBO_MODEL_PATH="${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/uav_models:${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/ugv_models:${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/sensor_models:${GAZEBO_MODEL_PATH:-}"
export DISPLAY="${DISPLAY:-:0}"

python3 "${PACKAGE_ROOT}/scripts/render_m32_trial_inputs.py" \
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

M3_GIT_HEAD="$(git -C "${REPO_ROOT}" rev-parse HEAD)"
M3_PACKAGE_TREE="$(git -C "${REPO_ROOT}" rev-parse HEAD:Modules/ground_aerial_benchmark)"
M2_PACKAGE_TREE="$(git -C "${REPO_ROOT}" rev-parse HEAD:Modules/aerial_ground_bridge)"
GROUND_SOURCE_SHA256="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["ground_source_sha256"])' "${RUN_ROOT}/overlay-manifest.json")"
SCENARIO_HASH="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["scenario_hash"])' "${RUN_ROOT}/render.json")"
MATRIX_SHA256="$(sha256sum "${MATRIX}" | awk '{print $1}')"
DOWNSTREAM_SOURCE_HASH="$(printf '%s\n%s\n' "${GROUND_SOURCE_SHA256}" "${M2_PACKAGE_TREE}" | sha256sum | awk '{print $1}')"
PX4_GIT_HEAD="$(git -C "${PX4_ROOT}" rev-parse HEAD)"
GAZEBO_VERSION="$(dpkg-query -W -f='${Version}' gazebo11)"
MOVEIT_VERSION="$(dpkg-query -W -f='${Version}' ros-noetic-moveit)"
UBUNTU_RELEASE="$(. /etc/os-release; printf '%s' "${VERSION_ID}")"
LAUNCH_COMMAND="roslaunch ground_aerial_benchmark m32_trial.launch strategy:=aerial world:=${RUN_ROOT}/world.sdf scenario_file:=${RUN_ROOT}/scenario.yaml aerial_scenario_file:=${RUN_ROOT}/aerial-scenario.yaml viewpoint_file:=${RUN_ROOT}/viewpoint.yaml"

python3 - "${RUN_ROOT}/provenance.json" <<PY
import json, sys
payload = {
    "strategy": "aerial", "scenario_id": "${SCENARIO_ID}",
    "scenario_hash": "${SCENARIO_HASH}", "matrix_path": "${MATRIX}",
    "matrix_sha256": "${MATRIX_SHA256}", "m3_git_head": "${M3_GIT_HEAD}",
    "m3_package_tree": "${M3_PACKAGE_TREE}", "m3_clean_at_launch": True,
    "ground_authority_root": "${GROUND_AUTHORITY}",
    "ground_authority_commit": "${GROUND_AUTHORITY_COMMIT}",
    "ground_feature_root": "${GROUND_FEATURE}",
    "ground_commit": "${GROUND_FEATURE_COMMIT}",
    "ground_source_sha256": "${GROUND_SOURCE_SHA256}",
    "ground_clean_at_launch": True,
    "downstream_source_hash": "${DOWNSTREAM_SOURCE_HASH}",
    "m2_package_tree": "${M2_PACKAGE_TREE}", "px4_git_head": "${PX4_GIT_HEAD}",
    "ros_distro": "${ROS_DISTRO}", "ubuntu_release": "${UBUNTU_RELEASE}",
    "gazebo_version": "${GAZEBO_VERSION}", "moveit_version": "${MOVEIT_VERSION}",
    "launch_command": "${LAUNCH_COMMAND}",
}
with open(sys.argv[1], "w", encoding="utf-8") as stream:
    json.dump(payload, stream, indent=2, sort_keys=True); stream.write("\n")
PY

set +e
timeout --signal=INT --kill-after=20s 360s \
  roslaunch ground_aerial_benchmark m32_trial.launch \
    gui:="${GUI}" strategy:=aerial world:="${RUN_ROOT}/world.sdf" \
    scenario_file:="${RUN_ROOT}/scenario.yaml" \
    aerial_scenario_file:="${RUN_ROOT}/aerial-scenario.yaml" \
    viewpoint_file:="${RUN_ROOT}/viewpoint.yaml" \
    result_file:="${RUN_ROOT}/result.json" \
    diagnostic_file:="${RUN_ROOT}/m32-diagnostics.json" \
    provenance_file:="${RUN_ROOT}/provenance.json" \
    brick_x:="${BRICK_X}" brick_y:="${BRICK_Y}" \
    brick_z:="${BRICK_Z}" brick_yaw:="${BRICK_YAW}" \
  >"${RUN_ROOT}/runtime.log" 2>&1
LAUNCH_EXIT_CODE="$?"
set -e

python3 "${PACKAGE_ROOT}/scripts/write_m32_manifest.py" \
  --run-dir "${RUN_ROOT}" --launch-exit-code "${LAUNCH_EXIT_CODE}" \
  >"${RUN_ROOT}/manifest.stdout.json"
printf '%s\n' "${RUN_ROOT}"
exit "${LAUNCH_EXIT_CODE}"
