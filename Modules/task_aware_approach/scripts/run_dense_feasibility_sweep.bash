#!/usr/bin/env bash
# Run one read-only dense feasibility proof against the real Ground runtime.
# shellcheck disable=SC1090,SC1091
set -euo pipefail

PACKAGE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO_ROOT="$(cd "${PACKAGE_ROOT}/../.." && pwd)"
GROUND_AUTHORITY="${P450_GROUND_AUTHORITY:-${REPO_ROOT}/.external/ground-authority}"
GROUND_AUTHORITY_COMMIT="72bea5be3a5d7944ee7413ca2bdcdab51baf6400"
GROUND_FEATURE="${P450_GROUND_M32_SOURCE:-${REPO_ROOT}/.external/ground-m32-source}"
GROUND_FEATURE_COMMIT="f452de316a11abd9259ce1139b37d7edc1625e31"
OVERLAY_ROOT="${P450_GROUND_OVERLAY_ROOT:-${REPO_ROOT}/build/m32_ground_noetic_overlay}"
OVERLAY_CONFIG="${REPO_ROOT}/Modules/ground_aerial_benchmark/config/m32_ground_overlay.yaml"
MATRIX="${PACKAGE_ROOT}/config/m4_smoke_scenarios.yaml"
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

test "${SCENARIO_ID}" = "direct_blocked_side_open"
test -n "${RUN_ROOT}"
test ! -e "${RUN_ROOT}"
test "$(git -C "${GROUND_AUTHORITY}" rev-parse HEAD)" = "${GROUND_AUTHORITY_COMMIT}"
test -z "$(git -C "${GROUND_AUTHORITY}" status --porcelain=v1 --untracked-files=all)"
test "$(git -C "${GROUND_FEATURE}" rev-parse HEAD)" = "${GROUND_FEATURE_COMMIT}"
test -z "$(git -C "${GROUND_FEATURE}" status --porcelain=v1 --untracked-files=all)"
test -z "$(git -C "${REPO_ROOT}" status --porcelain=v1 --untracked-files=all)"

mkdir -p "${RUN_ROOT}/ros-home" "${RUN_ROOT}/ros-log"
export ROS_HOME="${RUN_ROOT}/ros-home"
export ROS_LOG_DIR="${RUN_ROOT}/ros-log"
export PATH="${SYSTEM_PATH}"
unset CONDA_PREFIX CONDA_DEFAULT_ENV PYTHONHOME PYTHONPATH
export PYTHONDONTWRITEBYTECODE=1
source /opt/ros/noetic/setup.bash
export PYTHONPATH="${REPO_ROOT}/Modules/aerial_ground_bridge/src:${REPO_ROOT}/Modules/ground_aerial_benchmark/src:${PYTHONPATH:-}"
python3 "${REPO_ROOT}/Modules/ground_aerial_benchmark/scripts/verify_m32_overlay.py" \
  --config "${OVERLAY_CONFIG}" --overlay "${OVERLAY_ROOT}" \
  >"${RUN_ROOT}/overlay-verified.json"
cp "${OVERLAY_ROOT}/manifest.json" "${RUN_ROOT}/overlay-manifest.json"
source "${OVERLAY_ROOT}/devel/setup.bash" --extend

export PYTHONPATH="${PACKAGE_ROOT}/src:${PYTHONPATH:-}"
export ROS_PACKAGE_PATH="${PACKAGE_ROOT}:${REPO_ROOT}/Modules/aerial_ground_bridge:${REPO_ROOT}/Modules/ground_aerial_benchmark:${REPO_ROOT}/Modules:${ROS_PACKAGE_PATH}"
export GAZEBO_PLUGIN_PATH="${OVERLAY_ROOT}/devel/lib:${GAZEBO_PLUGIN_PATH:-}"
export DISPLAY="${DISPLAY:-:0}"
rospack profile >/dev/null
test "$(rospack find task_aware_approach)" = "${PACKAGE_ROOT}"
test "$(rospack find aerial_ground_bridge)" = \
  "${REPO_ROOT}/Modules/aerial_ground_bridge"

python3 "${REPO_ROOT}/Modules/ground_aerial_benchmark/scripts/render_m32_trial_inputs.py" \
  --matrix "${MATRIX}" --scenario-id "${SCENARIO_ID}" \
  --output "${RUN_ROOT}" >"${RUN_ROOT}/render.json"

mapfile -t VALUES < <(python3 - "${RUN_ROOT}/scenario.yaml" <<'PY'
import sys, yaml
scenario = yaml.safe_load(open(sys.argv[1], encoding="utf-8"))
obstacles = [item for item in scenario["obstacles"]
             if item["role"] == "traversal"]
if len(obstacles) != 1:
    raise SystemExit("dense sweep requires exactly one traversal obstacle")
obstacle = obstacles[0]
for value in scenario["brick_pose"]:
    print(value)
print(obstacle["model"])
for value in obstacle["pose"]:
    print(value)
for value in obstacle["size"]:
    print(value)
PY
)
BRICK_X="${VALUES[0]}"; BRICK_Y="${VALUES[1]}"
BRICK_Z="${VALUES[2]}"; BRICK_YAW="${VALUES[3]}"
OBSTACLE_MODEL="${VALUES[4]}"
OBSTACLE_X="${VALUES[5]}"; OBSTACLE_Y="${VALUES[6]}"
OBSTACLE_Z="${VALUES[7]}"; OBSTACLE_YAW="${VALUES[8]}"
OBSTACLE_SIZE_X="${VALUES[9]}"; OBSTACLE_SIZE_Y="${VALUES[10]}"
OBSTACLE_SIZE_Z="${VALUES[11]}"

M4_GIT_HEAD="$(git -C "${REPO_ROOT}" rev-parse HEAD)"
M4_PACKAGE_TREE="$(git -C "${REPO_ROOT}" rev-parse HEAD:Modules/task_aware_approach)"
GROUND_SOURCE_SHA256="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["ground_source_sha256"])' "${RUN_ROOT}/overlay-manifest.json")"
SCENARIO_HASH="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["scenario_hash"])' "${RUN_ROOT}/render.json")"
PARAMETER_SHA256="$(sha256sum "${PACKAGE_ROOT}/config/task_aware_approach.yaml" | awk '{print $1}')"
MATRIX_SHA256="$(sha256sum "${MATRIX}" | awk '{print $1}')"
OBSTACLE_SHA256="$(sha256sum "${RUN_ROOT}/traversal-obstacle.sdf" | awk '{print $1}')"
GAZEBO_VERSION="$(dpkg-query -W -f='${Version}' gazebo11)"

python3 - "${RUN_ROOT}/provenance.json" <<PY
import json, sys
payload = {
    "scenario_id": "${SCENARIO_ID}",
    "scenario_hash": "${SCENARIO_HASH}",
    "matrix_sha256": "${MATRIX_SHA256}",
    "parameter_sha256": "${PARAMETER_SHA256}",
    "obstacle_sdf_sha256": "${OBSTACLE_SHA256}",
    "m4_git_head": "${M4_GIT_HEAD}",
    "m4_package_tree": "${M4_PACKAGE_TREE}",
    "m4_clean_at_launch": True,
    "ground_authority_commit": "${GROUND_AUTHORITY_COMMIT}",
    "ground_commit": "${GROUND_FEATURE_COMMIT}",
    "ground_source_sha256": "${GROUND_SOURCE_SHA256}",
    "ground_clean_at_launch": True,
    "ros_distro": "${ROS_DISTRO}",
    "gazebo_version": "${GAZEBO_VERSION}",
}
with open(sys.argv[1], "w", encoding="utf-8") as stream:
    json.dump(payload, stream, indent=2, sort_keys=True); stream.write("\n")
PY

set +e
timeout --signal=INT --kill-after=20s 600s \
  roslaunch task_aware_approach dense_feasibility_sweep.launch \
    gui:="${GUI}" world:="${RUN_ROOT}/world.sdf" \
    output_file:="${RUN_ROOT}/dense-sweep.json" \
    scenario_id:="${SCENARIO_ID}" \
    brick_x:="${BRICK_X}" brick_y:="${BRICK_Y}" \
    brick_z:="${BRICK_Z}" brick_yaw:="${BRICK_YAW}" \
    obstacle_file:="${RUN_ROOT}/traversal-obstacle.sdf" \
    obstacle_model:="${OBSTACLE_MODEL}" \
    obstacle_x:="${OBSTACLE_X}" obstacle_y:="${OBSTACLE_Y}" \
    obstacle_z:="${OBSTACLE_Z}" obstacle_yaw:="${OBSTACLE_YAW}" \
    obstacle_size_x:="${OBSTACLE_SIZE_X}" \
    obstacle_size_y:="${OBSTACLE_SIZE_Y}" \
    obstacle_size_z:="${OBSTACLE_SIZE_Z}" \
  >"${RUN_ROOT}/runtime.log" 2>&1
LAUNCH_EXIT_CODE="$?"
set -e

python3 - "${RUN_ROOT}" "${LAUNCH_EXIT_CODE}" <<'PY'
import hashlib, json, pathlib, sys
root = pathlib.Path(sys.argv[1])
exit_code = int(sys.argv[2])
result = json.loads((root / "dense-sweep.json").read_text(encoding="utf-8"))
provenance = json.loads((root / "provenance.json").read_text(encoding="utf-8"))
if result.get("state") != "COMPLETE":
    raise SystemExit("dense feasibility sweep did not complete")
artifacts = {}
for name in ("dense-sweep.json", "provenance.json", "runtime.log",
             "scenario.yaml", "traversal-obstacle.sdf", "world.sdf",
             "overlay-manifest.json", "overlay-verified.json"):
    artifacts[name] = hashlib.sha256((root / name).read_bytes()).hexdigest()
manifest = {
    "state": "VERIFIED", "scenario_id": result["scenario_id"],
    "launch_exit_code": exit_code,
    "six_gate_feasible_count": result["summary"]["six_gate_feasible_count"],
    "runtime_feasible_count": result["summary"]["runtime_feasible_count"],
    "m4_git_head": provenance["m4_git_head"],
    "ground_authority_commit": provenance["ground_authority_commit"],
    "ground_commit": provenance["ground_commit"],
    "artifacts": artifacts,
}
(root / "manifest.json").write_text(
    json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8")
print(json.dumps(manifest, indent=2, sort_keys=True))
PY
