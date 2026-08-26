#!/usr/bin/env bash
# Host/overlay setup files are the audited runtime inputs below.
# shellcheck disable=SC1090,SC1091
set -euo pipefail

PACKAGE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO_ROOT="$(cd "${PACKAGE_ROOT}/../.." && pwd)"
GROUND_ROOT="${P450_GROUND_AUTHORITY:-${REPO_ROOT}/.external/ground-authority}"
GROUND_COMMIT="72bea5be3a5d7944ee7413ca2bdcdab51baf6400"
OVERLAY_ROOT="${REPO_ROOT}/build/m2_ground_manipulation_noetic_overlay"
OVERLAY_CONFIG="${PACKAGE_ROOT}/config/ground_manipulation_overlay.yaml"
RUN_ID="${M2_STEP3A_RUN_ID:-$(date +%Y%m%d_%H%M%S)}"
RUN_PARENT="${PACKAGE_ROOT}/docs/results/m2_step3a_static_smoke"
RUN_ROOT="${RUN_PARENT}/${RUN_ID}"
GUI="${M2_STEP3A_GUI:-false}"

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
mkdir -p "${RUN_ROOT}"

export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="${PACKAGE_ROOT}/src${PYTHONPATH:+:${PYTHONPATH}}"
source /opt/ros/noetic/setup.bash

python3 "${PACKAGE_ROOT}/scripts/prepare_ground_noetic_overlay.py" \
  --config "${OVERLAY_CONFIG}" \
  --overlay "${OVERLAY_ROOT}" \
  --clean-build --build \
  >"${RUN_ROOT}/overlay-build.log" 2>&1
source "${OVERLAY_ROOT}/devel/setup.bash" --extend
export ROS_PACKAGE_PATH="${REPO_ROOT}/Modules:${ROS_PACKAGE_PATH}"
export DISPLAY="${DISPLAY:-:0}"

M2_GIT_HEAD="$(git -C "${REPO_ROOT}" rev-parse HEAD)"
M2_PACKAGE_TREE="$(git -C "${REPO_ROOT}" rev-parse HEAD:Modules/aerial_ground_bridge)"
GROUND_SOURCE_SHA256="$(python3 -c \
  'import json,sys; print(json.load(open(sys.argv[1]))["ground_source_sha256"])' \
  "${OVERLAY_ROOT}/manifest.json")"
OVERLAY_MANIFEST_SHA256="$(sha256sum "${OVERLAY_ROOT}/manifest.json" | awk '{print $1}')"
GAZEBO_VERSION="$(dpkg-query -W -f='${Version}' gazebo11)"
MOVEIT_VERSION="$(dpkg-query -W -f='${Version}' ros-noetic-moveit)"
UBUNTU_RELEASE="$(. /etc/os-release; printf '%s' "${VERSION_ID}")"
LAUNCH_COMMAND="roslaunch aerial_ground_bridge m2_step3a_static_smoke.launch gui:=${GUI} result_file:=${RUN_ROOT}/result.json timeout:=120.0 minimum_lift:=0.10"

set +e
timeout --signal=INT --kill-after=20s 150s \
  roslaunch aerial_ground_bridge m2_step3a_static_smoke.launch \
    gui:="${GUI}" result_file:="${RUN_ROOT}/result.json" \
    timeout:=120.0 minimum_lift:=0.10 \
  >"${RUN_ROOT}/runtime.log" 2>&1
LAUNCH_EXIT_CODE="$?"
set -e

GROUND_CLEAN_AFTER=false
if test "$(git -C "${GROUND_ROOT}" rev-parse HEAD)" = "${GROUND_COMMIT}" && \
   test -z "$(git -C "${GROUND_ROOT}" status --porcelain=v1 --untracked-files=all)"; then
  GROUND_CLEAN_AFTER=true
fi
M2_TRACKED_CLEAN=false
if git -C "${REPO_ROOT}" diff --quiet && \
   git -C "${REPO_ROOT}" diff --cached --quiet; then
  M2_TRACKED_CLEAN=true
fi
M2_SOURCE_UNCHANGED_AFTER=false
if test "$(git -C "${REPO_ROOT}" rev-parse HEAD)" = "${M2_GIT_HEAD}" && \
   test "$(git -C "${REPO_ROOT}" rev-parse HEAD:Modules/aerial_ground_bridge)" = "${M2_PACKAGE_TREE}"; then
  M2_SOURCE_UNCHANGED_AFTER=true
fi

python3 - "${RUN_ROOT}/provenance.json" <<PY
import json
import os
import sys
import tempfile

payload = {
    "m2_git_head": "${M2_GIT_HEAD}",
    "m2_package_tree": "${M2_PACKAGE_TREE}",
    "m2_tracked_worktree_clean": ${M2_TRACKED_CLEAN^},
    "m2_source_unchanged_after": ${M2_SOURCE_UNCHANGED_AFTER^},
    "ground_git_head": "${GROUND_COMMIT}",
    "ground_source_sha256": "${GROUND_SOURCE_SHA256}",
    "ground_clean_before": True,
    "ground_clean_after": ${GROUND_CLEAN_AFTER^},
    "overlay_manifest_sha256": "${OVERLAY_MANIFEST_SHA256}",
    "ros_distro": "${ROS_DISTRO}",
    "gazebo_debian_version": "${GAZEBO_VERSION}",
    "moveit_debian_version": "${MOVEIT_VERSION}",
    "ubuntu_release": "${UBUNTU_RELEASE}",
    "launch_command": "${LAUNCH_COMMAND}",
}
destination = sys.argv[1]
with tempfile.NamedTemporaryFile(
        mode="w", encoding="utf-8", dir=os.path.dirname(destination),
        delete=False) as stream:
    json.dump(payload, stream, indent=2, sort_keys=True)
    stream.write("\n")
    temporary = stream.name
os.replace(temporary, destination)
PY

python3 "${PACKAGE_ROOT}/scripts/write_m2_step3a_manifest.py" \
  --run-dir "${RUN_ROOT}" \
  --overlay-manifest "${OVERLAY_ROOT}/manifest.json" \
  --launch-exit-code "${LAUNCH_EXIT_CODE}" \
  >"${RUN_ROOT}/manifest.stdout.json"

printf '%s\n' "${RUN_ROOT}"
