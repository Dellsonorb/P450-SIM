#!/usr/bin/env bash
# Run one frozen P450/M5/M4/Ground side-up baseline smoke.
# shellcheck disable=SC1090,SC1091
set -euo pipefail

PACKAGE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO_ROOT="$(cd "${PACKAGE_ROOT}/../.." && pwd)"
GROUND_AUTHORITY="${P450_GROUND_AUTHORITY:-${REPO_ROOT}/Ground}"
GROUND_AUTHORITY_COMMIT="72bea5be3a5d7944ee7413ca2bdcdab51baf6400"
GROUND_SOURCE="${P450_GROUND_NOETIC_SOURCE:-${REPO_ROOT}/Ground}"
GROUND_COMMIT="e3db0f95b9f827c1862d04555e575f5db3711b41"
PX4_ROOT="${P450_PX4_ROOT:-${REPO_ROOT}/.external/px4}"
PROMETHEUS_ROOT="${P450_PROMETHEUS_ROOT:-${REPO_ROOT}}"
P450_BASE_DEVEL="${P450_SENSOR_OVERLAY_DEVEL:-${REPO_ROOT}/devel}"
PROMETHEUS_DEVEL="$(realpath "${PROMETHEUS_ROOT}/devel")"
P450_BASE_DEVEL_REAL="$(realpath "${P450_BASE_DEVEL}")"
P450_LEGACY_MODULES="${P450_LEGACY_MODULES:-${REPO_ROOT}/Modules}"
OVERLAY_ROOT="${REPO_ROOT}/build/system_baseline_ground_noetic_overlay"
OVERLAY_CONFIG="${PACKAGE_ROOT}/config/ground_overlay.yaml"
PHYSICAL_MOBILE_PLUGIN="${PACKAGE_ROOT}/compat/noetic/physical_planar_handoff_plugin.cpp"
MATRIX="${PACKAGE_ROOT}/config/smoke_scenarios.yaml"
M1_FRONTEND_SOURCE="${REPO_ROOT}/Modules/brick_aerial_perception/src/brick_aerial_perception/mask_frontend.py"
M1_PERCEPTION_CONFIG="${REPO_ROOT}/Modules/brick_aerial_perception/config/perception.yaml"
FIXTURE_SOURCE="${PACKAGE_ROOT}/models/side_up_fixture/model.sdf"
STABILITY_SOURCE="${PACKAGE_ROOT}/src/system_baseline_freeze/stability.py"
VISUAL_EVIDENCE_SOURCE="${PACKAGE_ROOT}/scripts/frontend_visual_evidence_node.py"
STARTUP_STOW_SOURCE="${PACKAGE_ROOT}/scripts/startup_stow_node.py"
PAUSED_SPAWN_SOURCE="${PACKAGE_ROOT}/scripts/paused_spawn_barrier_node.py"
PHYSICS_COMPAT_SOURCE="${PACKAGE_ROOT}/src/system_baseline_freeze/physics_compat.py"
NAVIGATION_SELF_FILTER_CONFIG="${PACKAGE_ROOT}/config/navigation_self_filter.yaml"
SYSTEM_PATH="/opt/ros/noetic/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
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

source_hash() {
  python3 - "$1" <<'PY'
import hashlib, pathlib, sys
root = pathlib.Path(sys.argv[1])
digest = hashlib.sha256()
for path in sorted(item for item in root.rglob("*") if item.is_file()):
    relative = path.relative_to(root)
    if "__pycache__" in relative.parts or path.suffix in (".pyc", ".pyo"):
        continue
    if relative.parts[:2] == ("docs", "results"):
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
test ! -e "${RUN_ROOT}"
if [[ -e "${GROUND_AUTHORITY}/.git" ]]; then
  test "$(git -C "${GROUND_AUTHORITY}" rev-parse HEAD)" = "${GROUND_AUTHORITY_COMMIT}"
  test -z "$(git -C "${GROUND_AUTHORITY}" status --porcelain=v1 --untracked-files=all)"
else
  test "$(realpath "${GROUND_AUTHORITY}")" = "$(realpath "${REPO_ROOT}/Ground")"
fi
if [[ -e "${GROUND_SOURCE}/.git" ]]; then
  test "$(git -C "${GROUND_SOURCE}" rev-parse HEAD)" = "${GROUND_COMMIT}"
  test -z "$(git -C "${GROUND_SOURCE}" status --porcelain=v1 --untracked-files=all)"
else
  test "$(realpath "${GROUND_SOURCE}")" = "$(realpath "${REPO_ROOT}/Ground")"
fi
test -z "$(git -C "${REPO_ROOT}" status --porcelain=v1 --untracked-files=all)"
python3 - "${REPO_ROOT}" <<'PY'
import hashlib
import json
import pathlib
import sys

root = pathlib.Path(sys.argv[1])
lock = json.loads((root / "manifests/paper-artifact-lock.json").read_text())
required = (
    "Modules/system_baseline_freeze/scripts/run_baseline_smoke.bash",
    "Modules/task_aware_approach/config/task_aware_approach.yaml",
    "Modules/task_aware_approach/config/m5_task_aware.yaml",
    "Modules/task_aware_approach/src/task_aware_approach/aerial_evidence.py",
    "Modules/task_aware_approach/scripts/task_aware_approach_node.py",
)
for relative in required:
    expected = lock["files"].get(relative)
    actual = hashlib.sha256((root / relative).read_bytes()).hexdigest()
    if not expected or actual != expected:
        raise SystemExit("frozen runtime lock mismatch: " + relative)
PY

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
if ! python3 "${REPO_ROOT}/Modules/ground_aerial_benchmark/scripts/verify_m32_overlay.py" \
    --config "${OVERLAY_CONFIG}" --overlay "${OVERLAY_ROOT}" \
    >"${RUN_ROOT}/overlay-verify-before.json" 2>&1; then
  NEED_OVERLAY_BUILD=true
elif ! python3 - "${OVERLAY_ROOT}/manifest.json" "${PHYSICAL_MOBILE_PLUGIN}" <<'PY'
import hashlib, json, pathlib, sys
manifest = json.loads(pathlib.Path(sys.argv[1]).read_text())
replacement = manifest.get("compatibility_replacement") or {}
expected = hashlib.sha256(pathlib.Path(sys.argv[2]).read_bytes()).hexdigest()
raise SystemExit(0 if (
    replacement.get("kind") == "BUNKER_MOBILE_MANIPULATION_GAZEBO11" and
    replacement.get("replacement_sha256") == expected
) else 1)
PY
then
  NEED_OVERLAY_BUILD=true
fi
if [[ "${NEED_OVERLAY_BUILD}" == true ]]; then
  python3 "${REPO_ROOT}/Modules/aerial_ground_bridge/scripts/prepare_ground_noetic_overlay.py" \
    --config "${OVERLAY_CONFIG}" --overlay "${OVERLAY_ROOT}" \
    --bunker-mobile-manipulation-plugin "${PHYSICAL_MOBILE_PLUGIN}" \
    --clean-build --build \
    >"${RUN_ROOT}/overlay-build.log" 2>&1
fi
python3 "${REPO_ROOT}/Modules/ground_aerial_benchmark/scripts/verify_m32_overlay.py" \
  --config "${OVERLAY_CONFIG}" --overlay "${OVERLAY_ROOT}" \
  >"${RUN_ROOT}/overlay-verified.json"
cp "${OVERLAY_ROOT}/manifest.json" "${RUN_ROOT}/overlay-manifest.json"
source "${OVERLAY_ROOT}/devel/setup.bash" --extend
source "${PX4_ROOT}/Tools/setup_gazebo.bash" \
  "${PX4_ROOT}" "${PX4_ROOT}/build/amovlab_sitl_default" >/dev/null

# Prometheus carries an older brick_aerial_perception catkin devel wrapper.
# rospack correctly resolves this checkout, but roslaunch's executable search
# otherwise selects that stale wrapper first.  Put run-local libexec symlinks
# ahead of every inherited catkin prefix so the audited source package and the
# executed M1 nodes are identical without modifying either frozen tree.
SOURCE_LIBEXEC="${RUN_ROOT}/source-libexec"
mkdir -p "${SOURCE_LIBEXEC}/lib/brick_aerial_perception"
touch "${SOURCE_LIBEXEC}/.catkin"
for NODE_SOURCE in "${REPO_ROOT}"/Modules/brick_aerial_perception/scripts/*.py; do
  if [[ -x "${NODE_SOURCE}" ]]; then
    ln -s "${NODE_SOURCE}" \
      "${SOURCE_LIBEXEC}/lib/brick_aerial_perception/$(basename "${NODE_SOURCE}")"
  fi
done

mkdir -p "${RUN_ROOT}/plugin"
PLUGIN_SOURCE="${REPO_ROOT}/Modules/task_aware_approach/src/m5_aerial_sensor_quiescer.cpp"
PLUGIN_BINARY="${RUN_ROOT}/plugin/libm5_aerial_sensor_quiescer.so"
read -r -a PLUGIN_FLAGS <<< "$(pkg-config --cflags --libs gazebo roscpp)"
g++ -shared -fPIC -std=c++17 "${PLUGIN_SOURCE}" -o "${PLUGIN_BINARY}" \
  "${PLUGIN_FLAGS[@]}"

export PYTHONPATH="${PACKAGE_ROOT}/src:${REPO_ROOT}/Modules/task_aware_approach/scripts:${REPO_ROOT}/Modules/task_aware_approach/src:${REPO_ROOT}/Modules/aerial_traversability/src:${REPO_ROOT}/Modules/ground_aerial_benchmark/src:${REPO_ROOT}/Modules/aerial_ground_bridge/src:${REPO_ROOT}/Modules/brick_aerial_perception/src:${PYTHONPATH:-}"
export GAZEBO_PLUGIN_PATH="${RUN_ROOT}/plugin:${OVERLAY_ROOT}/devel/lib:${GAZEBO_PLUGIN_PATH:-}"
export ROS_PACKAGE_PATH="${PACKAGE_ROOT}:${REPO_ROOT}/Modules/task_aware_approach:${REPO_ROOT}/Modules/aerial_traversability:${REPO_ROOT}/Modules/ground_aerial_benchmark:${REPO_ROOT}/Modules/aerial_ground_bridge:${REPO_ROOT}/Modules/brick_aerial_perception:${REPO_ROOT}/Simulator/gazebo_simulator:${REPO_ROOT}/Modules/uav_control:${REPO_ROOT}/Modules:${PX4_ROOT}:${PX4_ROOT}/Tools/sitl_gazebo:${ROS_PACKAGE_PATH}"
ROS_PACKAGE_PATH="$(filter_colon_path "${ROS_PACKAGE_PATH}" \
  "${P450_LEGACY_MODULES}/task_aware_approach" \
  "${P450_LEGACY_MODULES}/aerial_traversability" \
  "${P450_LEGACY_MODULES}/ground_aerial_benchmark" \
  "${P450_LEGACY_MODULES}/aerial_ground_bridge" \
  "${P450_LEGACY_MODULES}/brick_aerial_perception" \
  "${P450_LEGACY_MODULES}/uav_control")"
# A historical deployment used a separate sensor overlay and removed that
# devel prefix to prevent stale M1 wrappers.  In a public all-in-one checkout
# the same prefix also owns uav_control_main, so removing it makes the frozen
# stack unlaunchable.  SOURCE_LIBEXEC below already pins the audited M1 nodes.
if [[ "${P450_BASE_DEVEL_REAL}" != "${PROMETHEUS_DEVEL}" ]]; then
  CMAKE_PREFIX_PATH="$(filter_colon_path \
    "${CMAKE_PREFIX_PATH}" "${P450_BASE_DEVEL_REAL}")"
fi
export CMAKE_PREFIX_PATH="${SOURCE_LIBEXEC}:${CMAKE_PREFIX_PATH}"
export ROS_PACKAGE_PATH
export GAZEBO_MODEL_PATH="${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/uav_models:${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/ugv_models:${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/sensor_models:${GAZEBO_MODEL_PATH:-}"
export DISPLAY="${DISPLAY:-:0}"
rospack profile >/dev/null
test "$(rospack find system_baseline_freeze)" = "${PACKAGE_ROOT}"
test "$(rospack find task_aware_approach)" = "${REPO_ROOT}/Modules/task_aware_approach"
M1_EXECUTABLE="$(python3 - <<'PY'
import roslib.packages
print(roslib.packages.find_node(
    "brick_aerial_perception", "aerial_brick_pose_node.py")[0])
PY
)"
test "$(readlink -f "${M1_EXECUTABLE}")" = \
  "${REPO_ROOT}/Modules/brick_aerial_perception/scripts/aerial_brick_pose_node.py"
roslaunch --files system_baseline_freeze baseline_m5_downstream.launch >/dev/null

python3 "${REPO_ROOT}/Modules/task_aware_approach/scripts/render_m5_step3_trial_inputs.py" \
  --matrix "${MATRIX}" --scenario-id "${SCENARIO_ID}" \
  --output "${RUN_ROOT}" >"${RUN_ROOT}/render.json"
RAW_WORLD="${RUN_ROOT}/world.sdf"
STABLE_WORLD="${RUN_ROOT}/world-stable.sdf"
PHYSICS_AUDIT="${RUN_ROOT}/physics-compatibility.json"
python3 "${PACKAGE_ROOT}/scripts/stabilize_world_physics.py" \
  --input "${RAW_WORLD}" --output "${STABLE_WORLD}" \
  --audit "${PHYSICS_AUDIT}"
mapfile -t BRICK_POSE < <(python3 - "${RUN_ROOT}/scenario.yaml" <<'PY'
import sys, yaml
for value in yaml.safe_load(open(sys.argv[1], encoding="utf-8"))["brick_pose"]:
    print(value)
PY
)

GIT_HEAD="$(git -C "${REPO_ROOT}" rev-parse HEAD)"
GROUND_SOURCE_SHA="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["ground_source_sha256"])' "${RUN_ROOT}/overlay-manifest.json")"
P450_SOURCE_SHA="$(source_hash "${REPO_ROOT}/Modules")"
DOWNSTREAM_SHA="$(printf '%s:%s' "${GIT_HEAD}" "${GROUND_SOURCE_SHA}" | sha256sum | awk '{print $1}')"
OVERLAY_MANIFEST_SHA="$(sha256sum "${RUN_ROOT}/overlay-manifest.json" | awk '{print $1}')"
BRICK_CONTRACT_SHA="$(sha256sum "${PACKAGE_ROOT}/config/brick_contract.yaml" | awk '{print $1}')"
M1_FRONTEND_SHA="$(sha256sum "${M1_FRONTEND_SOURCE}" | awk '{print $1}')"
M1_PERCEPTION_CONFIG_SHA="$(sha256sum "${M1_PERCEPTION_CONFIG}" | awk '{print $1}')"
FIXTURE_SHA="$(sha256sum "${FIXTURE_SOURCE}" | awk '{print $1}')"
STABILITY_SOURCE_SHA="$(sha256sum "${STABILITY_SOURCE}" | awk '{print $1}')"
VISUAL_EVIDENCE_SOURCE_SHA="$(sha256sum "${VISUAL_EVIDENCE_SOURCE}" | awk '{print $1}')"
STARTUP_STOW_SOURCE_SHA="$(sha256sum "${STARTUP_STOW_SOURCE}" | awk '{print $1}')"
PAUSED_SPAWN_SOURCE_SHA="$(sha256sum "${PAUSED_SPAWN_SOURCE}" | awk '{print $1}')"
PHYSICS_COMPAT_SOURCE_SHA="$(sha256sum "${PHYSICS_COMPAT_SOURCE}" | awk '{print $1}')"
NAVIGATION_SELF_FILTER_SHA="$(sha256sum "${NAVIGATION_SELF_FILTER_CONFIG}" | awk '{print $1}')"
RAW_WORLD_SHA="$(sha256sum "${RAW_WORLD}" | awk '{print $1}')"
STABLE_WORLD_SHA="$(sha256sum "${STABLE_WORLD}" | awk '{print $1}')"
GAZEBO_VERSION="$(dpkg-query -W -f='${Version}' gazebo11)"
MOVEIT_VERSION="$(dpkg-query -W -f='${Version}' ros-noetic-moveit)"
ROBOT_BODY_FILTER_VERSION="$(dpkg-query -W -f='${Version}' ros-noetic-robot-body-filter)"
python3 - "${RUN_ROOT}/provenance.json" "${PHYSICS_AUDIT}" <<PY
import json, sys
payload = {
    "scenario_id": "${SCENARIO_ID}",
    "git_head": "${GIT_HEAD}",
    "p450_source_sha256": "${P450_SOURCE_SHA}",
    "ground_authority_commit": "${GROUND_AUTHORITY_COMMIT}",
    "ground_commit": "${GROUND_COMMIT}",
    "ground_source_sha256": "${GROUND_SOURCE_SHA}",
    "downstream_source_hash": "${DOWNSTREAM_SHA}",
    "overlay_manifest_sha256": "${OVERLAY_MANIFEST_SHA}",
    "brick_contract_sha256": "${BRICK_CONTRACT_SHA}",
    "m1_frontend_sha256": "${M1_FRONTEND_SHA}",
    "m1_perception_config_sha256": "${M1_PERCEPTION_CONFIG_SHA}",
    "fixture_sha256": "${FIXTURE_SHA}",
    "stability_source_sha256": "${STABILITY_SOURCE_SHA}",
    "frontend_visual_evidence_source_sha256": "${VISUAL_EVIDENCE_SOURCE_SHA}",
    "startup_stow_source_sha256": "${STARTUP_STOW_SOURCE_SHA}",
    "paused_spawn_source_sha256": "${PAUSED_SPAWN_SOURCE_SHA}",
    "physics_compatibility_source_sha256": "${PHYSICS_COMPAT_SOURCE_SHA}",
    "navigation_self_filter_sha256": "${NAVIGATION_SELF_FILTER_SHA}",
    "raw_world_sha256": "${RAW_WORLD_SHA}",
    "stable_world_sha256": "${STABLE_WORLD_SHA}",
    "physics_compatibility": json.load(open(sys.argv[2], encoding="utf-8")),
    "ros_distro": "${ROS_DISTRO}",
    "gazebo_version": "${GAZEBO_VERSION}",
    "moveit_version": "${MOVEIT_VERSION}",
    "robot_body_filter_version": "${ROBOT_BODY_FILTER_VERSION}",
    "m1_executable": "${M1_EXECUTABLE}",
    "m1_executable_target": "$(readlink -f "${M1_EXECUTABLE}")",
    "repo_clean_at_launch": True,
    "ground_clean_at_launch": True,
}
with open(sys.argv[1], "w", encoding="utf-8") as stream:
    json.dump(payload, stream, indent=2, sort_keys=True); stream.write("\n")
PY

set +e
timeout --signal=INT --kill-after=25s 520s \
  roslaunch system_baseline_freeze baseline_trial.launch \
    gui:="${GUI}" world:="${STABLE_WORLD}" \
    scenario_id:="${SCENARIO_ID}" \
    scenario_file:="${RUN_ROOT}/scenario.yaml" \
    aerial_scenario_file:="${RUN_ROOT}/aerial-scenario.yaml" \
    viewpoint_file:="${RUN_ROOT}/viewpoint.yaml" \
    result_file:="${RUN_ROOT}/result.json" \
    diagnostic_file:="${RUN_ROOT}/ground-diagnostics.json" \
    m4_audit_file:="${RUN_ROOT}/m4-audit.json" \
    m5_audit_file:="${RUN_ROOT}/m5-audit.json" \
    provenance_file:="${RUN_ROOT}/provenance.json" \
    visual_evidence_dir:="${RUN_ROOT}/visual" \
    brick_x:="${BRICK_POSE[0]}" brick_y:="${BRICK_POSE[1]}" \
    brick_z:="${BRICK_POSE[2]}" brick_yaw:="${BRICK_POSE[3]}" \
  >"${RUN_ROOT}/runtime.log" 2>&1
LAUNCH_EXIT="$?"
set -e

python3 - "${RUN_ROOT}" "${SCENARIO_ID}" "${LAUNCH_EXIT}" \
  "${NAVIGATION_SELF_FILTER_CONFIG}" <<'PY'
import hashlib, json, math, pathlib, sys
from system_baseline_freeze.acceptance import safe_rejection_checks
from system_baseline_freeze.visual_evidence import validate_visual_manifest
root = pathlib.Path(sys.argv[1]); scenario = sys.argv[2]; launch_exit = int(sys.argv[3])
navigation_self_filter_config = pathlib.Path(sys.argv[4])
result = json.loads((root / "result.json").read_text())
provenance = json.loads((root / "provenance.json").read_text())
m4_audit = json.loads((root / "m4-audit.json").read_text())
visual_manifest_path = root / "visual" / "manifest.json"
visual_manifest = (json.loads(visual_manifest_path.read_text())
                   if visual_manifest_path.is_file() else {})
visual_checks = validate_visual_manifest(
    visual_manifest, root / "visual",
    require_distractor=scenario == "clear_nominal_side_up")
runtime_log = (root / "runtime.log").read_text(errors="replace")
success_expected = scenario != "no_safe_approach_side_up"
frontend = result.get("accepted_frontend_audit") or {}
frontend_detail = frontend.get("frontend") or {}
stability_release = result.get("brick_stability_at_release") or {}
stability_terminal = result.get("brick_stability_status") or {}
startup_stow = result.get("startup_stow_status") or {}
simulation_start = result.get("simulation_start_status") or {}
physics_compatibility = provenance.get("physics_compatibility") or {}
scan_filter = result.get("navigation_scan_self_filter") or {}
pick_log_compat = result.get("pick_log_compat_audit") or {}
occlusion_audit = result.get("occlusion_obstacle_audit") or {}
checks = {
    "launch_bounded_exit": launch_exit in (0, 124, 130),
    "infrastructure_complete": result.get("infrastructure_complete") is True,
    "one_shot_coarse": result.get("coarse_publish_count") == 1,
    "side_up_contract": (result.get("brick_contract") or {}).get("brick_orientation_mode") == "side_up",
    "nominal_dimensions": (result.get("brick_contract") or {}).get("brick_nominal_dimensions") == [0.24, 0.115, 0.053],
    "rgb_shape_frontend": (
        frontend.get("mask_frontend") == "rgb_shape_component" and
        frontend_detail.get("mode") == "rgb_shape_component" and
        isinstance(frontend_detail.get("selected_candidate"), dict)),
    "frontend_visual_evidence": all(
        value for key, value in visual_checks.items()
        if key != "distractor_rejected"),
    "brick_stability_release_ready": stability_release.get("state") == "READY",
    "fixture_present": result.get("side_up_fixture") is not None,
    "startup_stow_ready": (
        startup_stow.get("state") == "READY" and
        startup_stow.get("reason") == "MOVEIT_FJT_STOW_SETTLED" and
        startup_stow.get("motion_interface") ==
        "MoveIt plan -> FollowJointTrajectory" and
        startup_stow.get("shortcut_write_interfaces") == [] and
        (startup_stow.get("arrival") or {}).get("stable_duration", 0.0)
        >= 0.75),
    "gripper_preopen_verified": (
        (startup_stow.get("gripper_preopen") or {}).get("state") ==
        "VERIFIED" and
        abs(float((startup_stow.get("gripper_preopen") or {}).get(
            "target", math.inf))) <= 1e-12 and
        ((startup_stow.get("gripper_preopen") or {}).get("arrival") or {})
        .get("stable_duration", 0.0) >= 0.75 and
        ((startup_stow.get("gripper_preopen") or {}).get("arrival") or {})
        .get("max_error", math.inf) <= 0.08),
    "paused_spawn_initialization_audited": (
        simulation_start.get("state") == "READY" and
        simulation_start.get("reason") ==
        "PHYSICS_RELEASED_AFTER_SAFE_INITIALIZATION" and
        simulation_start.get("physics_paused_during_initialization") is True and
        simulation_start.get("runtime_write_interfaces") == [] and
        (simulation_start.get("initial_joint_audit") or {}).get(
            "maximum_error", math.inf) <= 0.02),
    "physics_compatibility_audited": (
        physics_compatibility.get("reason") ==
        "AG95_NOETIC_GAZEBO11_STABILITY" and
        physics_compatibility.get("source_max_step_size") == 0.004 and
        physics_compatibility.get("effective_max_step_size") == 0.001 and
        physics_compatibility.get("source_real_time_update_rate") == 250.0 and
        physics_compatibility.get("effective_real_time_update_rate") ==
        1000.0 and
        provenance.get("raw_world_sha256") == hashlib.sha256(
            (root / "world.sdf").read_bytes()).hexdigest() and
        provenance.get("stable_world_sha256") == hashlib.sha256(
            (root / "world-stable.sdf").read_bytes()).hexdigest()),
    "navigation_self_filter_audited": (
        int(scan_filter.get("pair_count", 0)) >= 5 and
        int(scan_filter.get("max_raw_finite_point_count", 0)) > 0 and
        int(scan_filter.get("max_removed_self_point_count", 0)) > 0 and
        provenance.get("robot_body_filter_version") and
        provenance.get("navigation_self_filter_sha256") == hashlib.sha256(
            navigation_self_filter_config.read_bytes()).hexdigest()),
}
if scenario == "clear_nominal_side_up":
    checks["frontend_visual_discrimination"] = (
        visual_checks.get("distractor_rejected") is True)
if scenario == "occluded_reachable_side_up":
    checks["persistent_occlusion_audited"] = (
        occlusion_audit.get("persistent_for_navigation") is True and
        occlusion_audit.get("costmap_observed_after_source") is True and
        occlusion_audit.get("removed") is False and
        isinstance(occlusion_audit.get("model_states_at_handoff"), dict) and
        len(occlusion_audit["model_states_at_handoff"]) == 1 and
        all(value is not None for value in
            occlusion_audit["model_states_at_handoff"].values()))
if success_expected:
    checks.update({
        "e2e_success": result.get("end_to_end_success") is True,
        "navigation_success": result.get("navigation_success") is True,
        "refine_success": result.get("refine_success") is True,
        "planning_success": result.get("planning_success") is True,
        "grasp_success": result.get("grasp_success") is True,
        "physical_lift": float(result.get("brick_lift", -1.0)) >= 0.10,
        "brick_stability_complete": stability_terminal.get("state") == "COMPLETE",
        "contact_qualified_attachment": (
            "contact-qualified brick attachment" in runtime_log and
            "left_contact=1" in runtime_log and
            "right_contact=1" in runtime_log),
        "pick_log_contract_audited": (
            pick_log_compat.get("normalized") is True and
            pick_log_compat.get("reason") ==
            "CONTACT_QUALIFIED_ATTACHMENT" and
            "left_contact=1" in pick_log_compat.get("source_message", "") and
            "right_contact=1" in pick_log_compat.get("source_message", "")),
    })
else:
    checks.update({
        "e2e_rejected": result.get("end_to_end_success") is False,
    })
    checks.update(safe_rejection_checks(result, m4_audit))
payload = {
    "scenario_id": scenario,
    "checks": checks,
    "passed": all(checks.values()),
    "result_sha256": hashlib.sha256((root / "result.json").read_bytes()).hexdigest(),
    "visual_manifest_sha256": (
        hashlib.sha256(visual_manifest_path.read_bytes()).hexdigest()
        if visual_manifest_path.is_file() else None),
    "visual_checks": visual_checks,
    "summary": {
        key: result.get(key) for key in (
            "phase_history", "failure_stage", "total_task_time",
            "navigation_error", "ground_refine_pose_error", "brick_lift",
            "approach_pose", "approach_status", "ground_task_status",
            "accepted_frontend_audit", "brick_stability_at_release",
            "brick_stability_status", "startup_stow_status",
            "simulation_start_status",
            "side_up_fixture", "navigation_scan_self_filter",
            "pick_log_compat_audit")
    },
}
(root / "acceptance.json").write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n")
print(json.dumps(payload, indent=2, sort_keys=True))
raise SystemExit(0 if payload["passed"] else 1)
PY
