#!/usr/bin/env bash
# Run one non-task-aware internal baseline in the frozen physical world.
# shellcheck disable=SC1090,SC1091
set -euo pipefail

PACKAGE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO_ROOT="$(cd "${PACKAGE_ROOT}/../.." && pwd)"
GROUND_AUTHORITY="${P450_GROUND_AUTHORITY:-${REPO_ROOT}/Ground}"
GROUND_SOURCE="${P450_GROUND_NOETIC_SOURCE:-${REPO_ROOT}/Ground}"
PX4_ROOT="${P450_PX4_ROOT:-${REPO_ROOT}/.external/px4}"
PROMETHEUS_ROOT="${P450_PROMETHEUS_ROOT:-${REPO_ROOT}}"
P450_BASE_DEVEL="${P450_SENSOR_OVERLAY_DEVEL:-${REPO_ROOT}/devel}"
OVERLAY_ROOT="${REPO_ROOT}/build/system_baseline_ground_noetic_overlay"
OVERLAY_CONFIG="${REPO_ROOT}/Modules/system_baseline_freeze/config/ground_overlay.yaml"
PHYSICAL_MOBILE_PLUGIN="${REPO_ROOT}/Modules/system_baseline_freeze/compat/noetic/physical_planar_handoff_plugin.cpp"
MATRIX="${REPO_ROOT}/Modules/system_baseline_freeze/config/smoke_scenarios.yaml"
RBP_MATRIX="${REPO_ROOT}/Modules/baselines/irm_base_placement/config/rbp_smoke_scenarios.yaml"
SYSTEM_PATH="/opt/ros/noetic/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
METHOD=""
SCENARIO_ID=""
RUN_ROOT=""
GUI="false"

filter_colon_path() {
  local input="$1"; shift
  local -a entries=() filtered=()
  local entry excluded is_excluded
  IFS=: read -r -a entries <<< "${input}"
  for entry in "${entries[@]}"; do
    is_excluded=false
    for excluded in "$@"; do
      [[ "${entry}" == "${excluded}" ]] && is_excluded=true && break
    done
    [[ "${is_excluded}" == true ]] || filtered+=("${entry}")
  done
  (IFS=:; printf '%s' "${filtered[*]}")
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --method) METHOD="$2"; shift 2 ;;
    --scenario-id) SCENARIO_ID="$2"; shift 2 ;;
    --run-dir) RUN_ROOT="$2"; shift 2 ;;
    --gui=true|--gui=false) GUI="${1#*=}"; shift ;;
    *) printf 'unknown argument: %s\n' "$1" >&2; exit 2 ;;
  esac
done

case "${METHOD}" in
  ground_only) STRATEGY="ground" ;;
  pose_only_uav|aerial_bev|rbp) STRATEGY="aerial" ;;
  *) printf 'unsupported internal baseline method: %s\n' "${METHOD}" >&2; exit 2 ;;
esac
if [[ "${METHOD}" == "rbp" ]]; then
  case "${SCENARIO_ID}" in
    clear_nominal_side_up|rbp_side_obstacle_side_up) MATRIX="${RBP_MATRIX}" ;;
    *) printf 'unsupported RBP smoke scenario: %s\n' "${SCENARIO_ID}" >&2; exit 2 ;;
  esac
else
  test "${SCENARIO_ID}" = "clear_nominal_side_up"
fi
test -n "${RUN_ROOT}"
test ! -e "${RUN_ROOT}"
test -z "$(git -C "${REPO_ROOT}" status --porcelain=v1 --untracked-files=all)"
if [[ -e "${GROUND_AUTHORITY}/.git" ]]; then
  test -z "$(git -C "${GROUND_AUTHORITY}" status --porcelain=v1 --untracked-files=all)"
else
  test "$(realpath "${GROUND_AUTHORITY}")" = "$(realpath "${REPO_ROOT}/Ground")"
fi
if [[ -e "${GROUND_SOURCE}/.git" ]]; then
  test -z "$(git -C "${GROUND_SOURCE}" status --porcelain=v1 --untracked-files=all)"
else
  test "$(realpath "${GROUND_SOURCE}")" = "$(realpath "${REPO_ROOT}/Ground")"
fi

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

NEED_OVERLAY_BUILD=false
if ! python3 "${REPO_ROOT}/Modules/system_baseline_freeze/scripts/prepare_scientific_ground_overlay.py" \
    --config "${OVERLAY_CONFIG}" --overlay "${OVERLAY_ROOT}" \
    --bunker-mobile-manipulation-plugin "${PHYSICAL_MOBILE_PLUGIN}" \
    --verify-only \
    >"${RUN_ROOT}/overlay-verify-before.json" 2>&1; then
  NEED_OVERLAY_BUILD=true
fi
if [[ "${NEED_OVERLAY_BUILD}" == true ]]; then
  python3 "${REPO_ROOT}/Modules/system_baseline_freeze/scripts/prepare_scientific_ground_overlay.py" \
    --config "${OVERLAY_CONFIG}" --overlay "${OVERLAY_ROOT}" \
    --bunker-mobile-manipulation-plugin "${PHYSICAL_MOBILE_PLUGIN}" \
    >"${RUN_ROOT}/overlay-build.log" 2>&1
fi
python3 "${REPO_ROOT}/Modules/system_baseline_freeze/scripts/prepare_scientific_ground_overlay.py" \
  --config "${OVERLAY_CONFIG}" --overlay "${OVERLAY_ROOT}" \
  --bunker-mobile-manipulation-plugin "${PHYSICAL_MOBILE_PLUGIN}" \
  --verify-only \
  >"${RUN_ROOT}/overlay-verified.json"
cp "${OVERLAY_ROOT}/manifest.json" "${RUN_ROOT}/overlay-manifest.json"
cp "${OVERLAY_ROOT}/scientific-isolation-manifest.json" \
  "${RUN_ROOT}/scientific-isolation-manifest.json"
GROUND_SOURCE_SHA="$(python3 - "${RUN_ROOT}/overlay-manifest.json" <<'PY'
import json
import pathlib
import sys

value = json.loads(pathlib.Path(sys.argv[1]).read_text(
    encoding="utf-8")).get("ground_source_sha256", "")
if (len(value) != 64 or
        any(character not in "0123456789abcdef" for character in value)):
    raise SystemExit("invalid Ground source SHA256 in overlay manifest")
print(value)
PY
)"
source "${OVERLAY_ROOT}/devel/setup.bash" --extend
source "${PX4_ROOT}/Tools/setup_gazebo.bash" \
  "${PX4_ROOT}" "${PX4_ROOT}/build/amovlab_sitl_default" >/dev/null

SOURCE_LIBEXEC="${RUN_ROOT}/source-libexec"
mkdir -p "${SOURCE_LIBEXEC}/lib/brick_aerial_perception"
touch "${SOURCE_LIBEXEC}/.catkin"
for node_source in "${REPO_ROOT}"/Modules/brick_aerial_perception/scripts/*.py; do
  if [[ -x "${node_source}" ]]; then
    ln -s "${node_source}" \
      "${SOURCE_LIBEXEC}/lib/brick_aerial_perception/$(basename "${node_source}")"
  fi
done
UAV_CONTROL_BINARY="${PROMETHEUS_ROOT}/devel/lib/prometheus_uav_control/uav_control_main"
test -x "${UAV_CONTROL_BINARY}"
mkdir -p "${SOURCE_LIBEXEC}/lib/prometheus_uav_control"
ln -s "${UAV_CONTROL_BINARY}" \
  "${SOURCE_LIBEXEC}/lib/prometheus_uav_control/uav_control_main"

if [[ "${METHOD}" == "aerial_bev" ]]; then
  mkdir -p "${RUN_ROOT}/plugin"
  plugin_source="${REPO_ROOT}/Modules/task_aware_approach/src/m5_aerial_sensor_quiescer.cpp"
  plugin_binary="${RUN_ROOT}/plugin/libm5_aerial_sensor_quiescer.so"
  read -r -a plugin_flags <<< "$(pkg-config --cflags --libs gazebo roscpp)"
  g++ -shared -fPIC -std=c++17 "${plugin_source}" -o "${plugin_binary}" \
    "${plugin_flags[@]}"
  export GAZEBO_PLUGIN_PATH="${RUN_ROOT}/plugin:${GAZEBO_PLUGIN_PATH:-}"
fi

export PYTHONPATH="${PACKAGE_ROOT}/src:${REPO_ROOT}/Modules/baselines/irm_base_placement/src:${REPO_ROOT}/Modules/system_baseline_freeze/src:${REPO_ROOT}/Modules/system_baseline_freeze/scripts:${REPO_ROOT}/Modules/task_aware_approach/scripts:${REPO_ROOT}/Modules/task_aware_approach/src:${REPO_ROOT}/Modules/aerial_traversability/src:${REPO_ROOT}/Modules/ground_aerial_benchmark/src:${REPO_ROOT}/Modules/aerial_ground_bridge/src:${REPO_ROOT}/Modules/brick_aerial_perception/src:${PYTHONPATH:-}"
export GAZEBO_PLUGIN_PATH="${OVERLAY_ROOT}/devel/lib:${GAZEBO_PLUGIN_PATH:-}"
export ROS_PACKAGE_PATH="${PACKAGE_ROOT}:${REPO_ROOT}/Modules/baselines/irm_base_placement:${REPO_ROOT}/Modules/system_baseline_freeze:${REPO_ROOT}/Modules/task_aware_approach:${REPO_ROOT}/Modules/aerial_traversability:${REPO_ROOT}/Modules/ground_aerial_benchmark:${REPO_ROOT}/Modules/aerial_ground_bridge:${REPO_ROOT}/Modules/brick_aerial_perception:${REPO_ROOT}/Simulator/gazebo_simulator:${REPO_ROOT}/Modules/uav_control:${REPO_ROOT}/Modules:${PX4_ROOT}:${PX4_ROOT}/Tools/sitl_gazebo:${ROS_PACKAGE_PATH}"
CMAKE_PREFIX_PATH="$(filter_colon_path "${CMAKE_PREFIX_PATH}" "${P450_BASE_DEVEL}")"
export CMAKE_PREFIX_PATH="${SOURCE_LIBEXEC}:${CMAKE_PREFIX_PATH}"
export ROS_PACKAGE_PATH
export GAZEBO_MODEL_PATH="${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/uav_models:${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/ugv_models:${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/sensor_models:${GAZEBO_MODEL_PATH:-}"
export DISPLAY="${DISPLAY:-:0}"
rospack profile >/dev/null
test "$(rospack find paper_benchmark)" = "${PACKAGE_ROOT}"
test "$(rospack find system_baseline_freeze)" = "${REPO_ROOT}/Modules/system_baseline_freeze"

python3 "${REPO_ROOT}/Modules/task_aware_approach/scripts/render_m5_step3_trial_inputs.py" \
  --matrix "${MATRIX}" --scenario-id "${SCENARIO_ID}" \
  --output "${RUN_ROOT}" >"${RUN_ROOT}/render.json"
python3 "${REPO_ROOT}/Modules/system_baseline_freeze/scripts/stabilize_world_physics.py" \
  --input "${RUN_ROOT}/world.sdf" \
  --output "${RUN_ROOT}/world-stable.sdf" \
  --audit "${RUN_ROOT}/physics-compatibility.json"
mapfile -t BRICK_POSE < <(python3 - "${RUN_ROOT}/scenario.yaml" <<'PY'
import sys, yaml
for value in yaml.safe_load(open(sys.argv[1], encoding="utf-8"))["brick_pose"]:
    print(value)
PY
)

GIT_HEAD="$(git -C "${REPO_ROOT}" rev-parse HEAD)"
GROUND_HEAD="e3db0f95b9f827c1862d04555e575f5db3711b41"
GROUND_AUTHORITY_HEAD="72bea5be3a5d7944ee7413ca2bdcdab51baf6400"
if [[ -e "${GROUND_SOURCE}/.git" ]]; then
  GROUND_HEAD="$(git -C "${GROUND_SOURCE}" rev-parse HEAD)"
fi
if [[ -e "${GROUND_AUTHORITY}/.git" ]]; then
  GROUND_AUTHORITY_HEAD="$(git -C "${GROUND_AUTHORITY}" rev-parse HEAD)"
fi
DOWNSTREAM_SHA="$(printf '%s:%s' "${GIT_HEAD}" "${GROUND_HEAD}" | sha256sum | awk '{print $1}')"
P450_SOURCE_SHA="$(printf '%s:%s:%s' \
  "$(git -C "${PX4_ROOT}" rev-parse HEAD)" \
  "$(git -C "${PROMETHEUS_ROOT}" rev-parse HEAD)" \
  "$(git -C "$(cd "${P450_BASE_DEVEL}/.." && pwd)" rev-parse HEAD)" |
  sha256sum | awk '{print $1}')"
GAZEBO_VERSION_OUTPUT="$(gzserver --version 2>/dev/null || true)"
GAZEBO_VERSION="$(sed -n -E \
  '1s/^Gazebo multi-robot simulator, version //p' \
  <<< "${GAZEBO_VERSION_OUTPUT}")"
MOVEIT_VERSION="$(dpkg-query -W -f='${Version}' ros-noetic-moveit 2>/dev/null)"
python3 - "${RUN_ROOT}/provenance.json" <<PY
import json, pathlib, sys
payload = {
    "scenario_id": "${SCENARIO_ID}",
    "benchmark_method": "${METHOD}",
    "git_head": "${GIT_HEAD}",
    "ground_authority_commit": "${GROUND_AUTHORITY_HEAD}",
    "ground_commit": "${GROUND_HEAD}",
    "ground_source_sha256": "${GROUND_SOURCE_SHA}",
    "downstream_source_hash": "${DOWNSTREAM_SHA}",
    "p450_source_sha256": "${P450_SOURCE_SHA}",
    "ros_distro": "${ROS_DISTRO}",
    "gazebo_version": "${GAZEBO_VERSION}",
    "moveit_version": "${MOVEIT_VERSION}",
    "repo_clean_at_launch": True,
    "ground_clean_at_launch": True,
}
pathlib.Path(sys.argv[1]).write_text(
    json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
PY

set +e
timeout --signal=INT --kill-after=25s 620s \
  roslaunch paper_benchmark paper_trial.launch \
    gui:="${GUI}" world:="${RUN_ROOT}/world-stable.sdf" \
    scenario_id:="${SCENARIO_ID}" method:="${METHOD}" \
    strategy:="${STRATEGY}" \
    scenario_file:="${RUN_ROOT}/scenario.yaml" \
    aerial_scenario_file:="${RUN_ROOT}/aerial-scenario.yaml" \
    viewpoint_file:="${RUN_ROOT}/viewpoint.yaml" \
    result_file:="${RUN_ROOT}/result.json" \
    diagnostic_file:="${RUN_ROOT}/ground-diagnostics.json" \
    m5_audit_file:="${RUN_ROOT}/m5-audit.json" \
    evaluator_file:="${RUN_ROOT}/evaluator.json" \
    provenance_file:="${RUN_ROOT}/provenance.json" \
    brick_x:="${BRICK_POSE[0]}" brick_y:="${BRICK_POSE[1]}" \
    brick_z:="${BRICK_POSE[2]}" brick_yaw:="${BRICK_POSE[3]}" \
  >"${RUN_ROOT}/runtime.log" 2>&1
LAUNCH_EXIT="$?"
set -e

python3 - "${RUN_ROOT}" "${METHOD}" "${LAUNCH_EXIT}" <<'PY'
import json, pathlib, sys
root = pathlib.Path(sys.argv[1])
method = sys.argv[2]
launch_exit = int(sys.argv[3])
result_path = root / "result.json"
if not result_path.is_file():
    payload = {"passed": False, "checks": {"result_present": False},
               "infrastructure_failure": "RESULT_MISSING"}
else:
    result = json.loads(result_path.read_text(encoding="utf-8"))
    evaluator_path = root / "evaluator.json"
    evaluator = (json.loads(evaluator_path.read_text(encoding="utf-8"))
                 if evaluator_path.is_file() else {})
    audit = result.get("method_runtime_audit") or {}
    checks = {
        "bounded_launch_exit": launch_exit in (0, 1, 124, 130),
        "infrastructure_complete": result.get("infrastructure_complete") is True,
        "method_bound": result.get("benchmark_method") == method,
        "one_shot_coarse": result.get("coarse_publish_count") == 1,
        "candidate_policy": (
            audit.get("m4_candidate_generation_enabled") is False and
            audit.get("candidate_policy") == (
                "sampled_reachability_ik" if method == "rbp" else
                "pose_only_single_candidate" if method in
                ("pose_only_uav", "aerial_bev") else
                "ground_initial_discovery")),
        "navigation_success": result.get("navigation_success") is True,
        "refine_success": result.get("refine_success") is True,
        "planning_success": result.get("planning_success") is True,
        "grasp_success": result.get("grasp_success") is True,
        "runtime_task_state": evaluator.get("runtime_task_state") == "SUCCEEDED",
        "evaluator_task_outcome": (
            evaluator.get("evaluator_task_outcome") == "RETRIEVAL_SUCCESS" and
            evaluator.get("invalid_trial") is False),
        "physical_lift": float(evaluator.get("lift_height", -1.0)) >= 0.10,
    }
    if method == "ground_only":
        checks["ground_source"] = (
            (result.get("ground_discovery_status") or {}).get("state") == "FOUND" and
            float(result.get("p450_flight_time", -1.0)) == 0.0)
    elif method == "pose_only_uav":
        sequence = result.get("viewpoint_sequence_status") or {}
        checks["three_view_pose_source"] = (
            sequence.get("ready") is True and
            sequence.get("completed_viewpoints") == result.get("expected_viewpoint_ids") and
            audit.get("m5_mapper_required") is False)
    elif method == "aerial_bev":
        checks["aerial_bev_gate"] = (
            audit.get("m5_mapper_required") is True and
            isinstance(result.get("aerial_bev_evidence"), dict))
    elif method == "rbp":
        approach = result.get("approach_status") or {}
        checks["rbp_reachability"] = (
            audit.get("reachability_map_required") is True and
            approach.get("baseline") == "rbp" and
            int(approach.get("candidate_count", 0)) > 1 and
            isinstance(approach.get("selected_candidate"), dict))
    payload = {"passed": all(checks.values()), "checks": checks,
               "method": method}
(root / "acceptance.json").write_text(
    json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
raise SystemExit(0 if payload["passed"] else 1)
PY
