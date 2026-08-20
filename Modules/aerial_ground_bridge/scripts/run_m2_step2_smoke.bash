#!/usr/bin/env bash
# Runtime setup files are supplied by the audited host/overlay paths below.
# shellcheck disable=SC1090,SC1091
set -euo pipefail

PACKAGE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO_ROOT="$(cd "${PACKAGE_ROOT}/../.." && pwd)"
GROUND_ROOT="/home/lu/navCarProject_ws/bunker_aubo_ws"
GROUND_COMMIT="72bea5be3a5d7944ee7413ca2bdcdab51baf6400"
OVERLAY_ROOT="${REPO_ROOT}/build/m2_ground_noetic_overlay"
RUN_ID="${M2_STEP2_RUN_ID:-$(date +%Y%m%d_%H%M%S)}"
RUN_ROOT="${PACKAGE_ROOT}/docs/results/m2_step2_shared_world/${RUN_ID}"
GUI="${M2_STEP2_GUI:-false}"
LAUNCH_COMMAND="roslaunch aerial_ground_bridge m2_step2_smoke.launch gui:=${GUI} output_file:=${RUN_ROOT}/result.json provenance_file:=${RUN_ROOT}/provenance.json timeout:=150"

test "$(git -C "${GROUND_ROOT}" rev-parse HEAD)" = "${GROUND_COMMIT}"
test -z "$(git -C "${GROUND_ROOT}" status --porcelain --untracked-files=all)"
test -z "$(git -C "${REPO_ROOT}" status --porcelain --untracked-files=all)"

source /opt/ros/noetic/setup.bash
source /home/lu/P450/prometheus/Prometheus/devel/setup.bash --extend
source "${REPO_ROOT}/devel/setup.bash" --extend

PYTHONDONTWRITEBYTECODE=1 rosrun aerial_ground_bridge \
  prepare_ground_noetic_overlay.py --build > /tmp/m2_step2_overlay_prepare.log
source "${OVERLAY_ROOT}/devel/setup.bash" --extend
source /home/lu/P450/px4/prometheus_px4/Tools/setup_gazebo.bash \
  /home/lu/P450/px4/prometheus_px4 \
  /home/lu/P450/px4/prometheus_px4/build/amovlab_sitl_default \
  > /tmp/m2_step2_gazebo_env.log

export ROS_PACKAGE_PATH="${REPO_ROOT}/Modules/brick_aerial_perception:${REPO_ROOT}/Simulator/gazebo_simulator:${REPO_ROOT}/Modules/uav_control:/home/lu/P450/px4/prometheus_px4:/home/lu/P450/px4/prometheus_px4/Tools/sitl_gazebo:${ROS_PACKAGE_PATH}"
export GAZEBO_MODEL_PATH="${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/uav_models:${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/ugv_models:${REPO_ROOT}/Simulator/gazebo_simulator/gazebo_models/sensor_models:${GAZEBO_MODEL_PATH:-}"

mkdir -p "${RUN_ROOT}"
M2_GIT_HEAD="$(git -C "${REPO_ROOT}" rev-parse HEAD)"
M2_PACKAGE_TREE="$(git -C "${REPO_ROOT}" rev-parse HEAD:Modules/aerial_ground_bridge)"
OVERLAY_MANIFEST_SHA256="$(sha256sum "${OVERLAY_ROOT}/manifest.json" | awk '{print $1}')"
GROUND_SOURCE_SHA256="$(/usr/bin/python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["ground_source_sha256"])' "${OVERLAY_ROOT}/manifest.json")"
GAZEBO_VERSION="$(dpkg-query -W -f='${Version}' gazebo11)"
UBUNTU_RELEASE="$(. /etc/os-release; printf '%s' "${VERSION_ID}")"

/usr/bin/python3 - "${RUN_ROOT}/provenance.json" <<PY
import json, sys
payload = {
    "m2_git_head": "${M2_GIT_HEAD}",
    "m2_package_tree": "${M2_PACKAGE_TREE}",
    "m2_worktree_clean": True,
    "ground_git_head": "${GROUND_COMMIT}",
    "ground_source_sha256": "${GROUND_SOURCE_SHA256}",
    "ground_worktree_clean": True,
    "overlay_manifest_sha256": "${OVERLAY_MANIFEST_SHA256}",
    "ros_distro": "${ROS_DISTRO}",
    "gazebo_debian_version": "${GAZEBO_VERSION}",
    "ubuntu_release": "${UBUNTU_RELEASE}",
    "launch_command": "${LAUNCH_COMMAND}",
}
with open(sys.argv[1], "w", encoding="utf-8") as stream:
    json.dump(payload, stream, indent=2, sort_keys=True)
    stream.write("\n")
PY

set +e
bash -lc "source /opt/ros/noetic/setup.bash && source /home/lu/P450/prometheus/Prometheus/devel/setup.bash --extend && source '${REPO_ROOT}/devel/setup.bash' --extend && source '${OVERLAY_ROOT}/devel/setup.bash' --extend && source /home/lu/P450/px4/prometheus_px4/Tools/setup_gazebo.bash /home/lu/P450/px4/prometheus_px4 /home/lu/P450/px4/prometheus_px4/build/amovlab_sitl_default >/dev/null && export ROS_PACKAGE_PATH='${ROS_PACKAGE_PATH}' && export GAZEBO_MODEL_PATH='${GAZEBO_MODEL_PATH}' && ${LAUNCH_COMMAND}" \
  2>&1 | tee "${RUN_ROOT}/runtime.log"
LAUNCH_EXIT="${PIPESTATUS[0]}"
set -e
test "${LAUNCH_EXIT}" -eq 0

PYTHONDONTWRITEBYTECODE=1 rosrun aerial_ground_bridge \
  write_m2_step2_manifest.py --run-dir "${RUN_ROOT}" \
  > "${RUN_ROOT}/manifest.stdout.json"
printf '%s\n' "${RUN_ROOT}"
