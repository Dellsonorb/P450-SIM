#!/usr/bin/env bash
# Build only the REQUIRED clean-reproduction PX4 and Livox Gazebo plugins.
set -euo pipefail

TOOLS_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
PAPER_ROOT=""
REPO_ROOT=""
PX4_ROOT=""
CLEAN_WORKSPACE=""
EVIDENCE_ROOT=""
RESUME_CURRENT_BUILD=0

while (($#)); do
  case "$1" in
    --paper-root) PAPER_ROOT="$2"; shift 2 ;;
    --repo-root) REPO_ROOT="$2"; shift 2 ;;
    --px4-root) PX4_ROOT="$2"; shift 2 ;;
    --clean-workspace) CLEAN_WORKSPACE="$2"; shift 2 ;;
    --evidence-root) EVIDENCE_ROOT="$2"; shift 2 ;;
    --resume-current-build) RESUME_CURRENT_BUILD=1; shift ;;
    *) printf 'unknown argument: %s\n' "$1" >&2; exit 64 ;;
  esac
done

for value in PAPER_ROOT REPO_ROOT PX4_ROOT CLEAN_WORKSPACE EVIDENCE_ROOT; do
  if [[ -z "${!value}" ]]; then
    printf 'missing required argument: %s\n' "$value" >&2
    exit 64
  fi
done

PAPER_ROOT="$(realpath -e "$PAPER_ROOT")"
REPO_ROOT="$(realpath -e "$REPO_ROOT")"
PX4_ROOT="$(realpath -e "$PX4_ROOT")"
CLEAN_WORKSPACE="$(realpath -e "$CLEAN_WORKSPACE")"
EVIDENCE_ROOT="$(realpath -e "$EVIDENCE_ROOT")"
cd "$PAPER_ROOT"

PYTHONPATH="$TOOLS_ROOT" /usr/bin/python3 - "$PAPER_ROOT" "$REPO_ROOT" \
  "$PX4_ROOT" "$CLEAN_WORKSPACE" <<'PY'
import pathlib
import sys
from hermetic_runtime.build_contract import validate_build_layout
validate_build_layout(*(pathlib.Path(value) for value in sys.argv[1:]))
PY

EXPECTED_CANDIDATE=6809c15e3919d1aa3acb6518ad61c49e4150435f
EXPECTED_PX4=713814f4eea5990e49dd776a38a36ad53e171f60
EXPECTED_SITL_GAZEBO=9566172e7c0760f66681304b963d675c5b120daf
[[ "$(git -C "$REPO_ROOT" rev-parse HEAD)" == "$EXPECTED_CANDIDATE" ]]
[[ -z "$(git -C "$REPO_ROOT" status --porcelain=v1)" ]]
[[ "$(git -C "$PX4_ROOT" rev-parse HEAD)" == "$EXPECTED_PX4" ]]
[[ -z "$(git -C "$PX4_ROOT" status --porcelain=v1)" ]]
[[ "$(git -C "$PX4_ROOT/Tools/sitl_gazebo" rev-parse HEAD)" == \
  "$EXPECTED_SITL_GAZEBO" ]]
[[ -z "$(git -C "$PX4_ROOT/Tools/sitl_gazebo" status --porcelain=v1)" ]]

PX4_BUILD="$PX4_ROOT/build/amovlab_sitl_default"
PX4_PLUGIN_DIR="$PX4_BUILD/build_gazebo"
PX4_PLUGIN_SOURCE="$PAPER_ROOT/workspaces/plugin-sources/sitl_gazebo-9566172"
LIVOX_SOURCE="$REPO_ROOT/Simulator/livox_laser_gazebo_plugins"
LIVOX_BUILD="$PAPER_ROOT/workspaces/plugin-build-6809c15/livox"
DEVEL="$CLEAN_WORKSPACE/devel"
MANIFEST="$EVIDENCE_ROOT/plugin-build-manifest.json"
BUILD_HOME="$PAPER_ROOT/workspaces/plugin-build-6809c15/home"
BUILD_TMP="$PAPER_ROOT/workspaces/plugin-build-6809c15/tmp"
BUILD_CACHE="$PAPER_ROOT/workspaces/plugin-build-6809c15/cache"

[[ -f "$PX4_BUILD/CMakeCache.txt" ]]
[[ -x "$PX4_BUILD/bin/px4" ]]
[[ "$(git -C "$PX4_PLUGIN_SOURCE" rev-parse HEAD)" == \
  "$EXPECTED_SITL_GAZEBO" ]]
[[ "$PX4_PLUGIN_SOURCE" == "$PAPER_ROOT/"* ]]
[[ -z "$(git -C "$PX4_PLUGIN_SOURCE" status --porcelain=v1)" ]]
[[ "$(git -C "$PX4_PLUGIN_SOURCE/external/OpticalFlow" rev-parse HEAD)" == \
  acb25b2306997547d9a8c2a27863a69183a43524 ]]
[[ -f "$DEVEL/setup.bash" ]]
[[ ! -e "$MANIFEST" ]]
if find "$PX4_PLUGIN_DIR" -mindepth 1 -print -quit 2>/dev/null | grep -q .; then
  if ((RESUME_CURRENT_BUILD == 0)); then
    printf 'refusing to reuse non-empty PX4 Gazebo build directory: %s\n' \
      "$PX4_PLUGIN_DIR" >&2
    exit 65
  fi
  [[ -f "$PX4_PLUGIN_DIR/CMakeCache.txt" ]]
  grep -Fqx \
    "CMAKE_HOME_DIRECTORY:INTERNAL=$PX4_PLUGIN_SOURCE" \
    "$PX4_PLUGIN_DIR/CMakeCache.txt"
  if grep -Fq '/home/lu/navCarProject_ws' "$PX4_PLUGIN_DIR/CMakeCache.txt"; then
    printf 'historical path in current PX4 Gazebo build cache\n' >&2
    exit 65
  fi
fi
[[ ! -e "$LIVOX_BUILD" ]]
[[ ! -e "$DEVEL/lib/liblivox_laser_gazebo_plugins.so" ]]

mkdir -p "$PX4_PLUGIN_DIR" "$BUILD_HOME" "$BUILD_TMP" "$BUILD_CACHE" \
  "$(dirname "$LIVOX_BUILD")"

SYSTEM_PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
PX4_TARGETS=(gazebo_gps_plugin gazebo_multirotor_base_plugin \
  gazebo_motor_model gazebo_groundtruth_plugin gazebo_magnetometer_plugin \
  gazebo_barometer_plugin gazebo_mavlink_interface gazebo_imu_plugin)
PX4_MAVLINK_INCLUDE="$PX4_ROOT/mavlink/include"
[[ -f "$PX4_MAVLINK_INCLUDE/mavlink/v2.0/mavlink_types.h" ]]
PX4_CONFIGURE_COMMAND="/usr/bin/cmake -S $PX4_PLUGIN_SOURCE -B $PX4_PLUGIN_DIR -G Ninja -DCMAKE_INSTALL_PREFIX=$CLEAN_WORKSPACE/install -D_MAVLINK_INCLUDE_DIR=$PX4_MAVLINK_INCLUDE -DSEND_ODOMETRY_DATA=ON -DGENERATE_ROS_MODELS=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo"
PX4_COMMAND="$PX4_CONFIGURE_COMMAND && /usr/bin/cmake --build $PX4_PLUGIN_DIR --target ${PX4_TARGETS[*]} --parallel 2"
if ((RESUME_CURRENT_BUILD == 1)); then
  [[ -f "$EVIDENCE_ROOT/px4-component-plugin-build.log" ]]
else
  [[ ! -e "$EVIDENCE_ROOT/px4-component-plugin-build.log" ]]
fi
# shellcheck disable=SC2016
env -i \
  HOME="$BUILD_HOME" USER="${USER:-lu}" LOGNAME="${LOGNAME:-lu}" \
  LANG=C.UTF-8 LC_ALL=C.UTF-8 PATH="$SYSTEM_PATH" \
  TMPDIR="$BUILD_TMP" XDG_CACHE_HOME="$BUILD_CACHE" \
  CCACHE_DISABLE=1 PYTHONDONTWRITEBYTECODE=1 \
  /bin/bash --noprofile --norc -c \
  'set -euo pipefail
   source_path="$1"; build_path="$2"; install_root="$3"; mavlink_include="$4"; shift 4
   /usr/bin/cmake -S "$source_path" -B "$build_path" -G Ninja -DCMAKE_INSTALL_PREFIX="$install_root/install" -D_MAVLINK_INCLUDE_DIR="$mavlink_include" -DSEND_ODOMETRY_DATA=ON -DGENERATE_ROS_MODELS=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
   /usr/bin/cmake --build "$build_path" --target "$@" --parallel 2' \
  build-px4-plugins "$PX4_PLUGIN_SOURCE" "$PX4_PLUGIN_DIR" \
  "$CLEAN_WORKSPACE" "$PX4_MAVLINK_INCLUDE" "${PX4_TARGETS[@]}" \
  >>"$EVIDENCE_ROOT/px4-component-plugin-build.log" 2>&1

PX4_SOURCE_STATUS="$(git -C "$PX4_PLUGIN_SOURCE" status --porcelain=v1)"
if [[ -n "$PX4_SOURCE_STATUS" ]]; then
  if [[ "$PX4_SOURCE_STATUS" == ' M .gitignore' ]]; then
    git -C "$PX4_PLUGIN_SOURCE" restore --source=HEAD -- .gitignore
  elif [[ "$PX4_SOURCE_STATUS" == \
      $' M .gitignore\n M models/p600/p600.sdf' ]]; then
    git -C "$PX4_PLUGIN_SOURCE" restore --source=HEAD -- \
      .gitignore models/p600/p600.sdf
  else
    printf 'unexpected PX4 plugin source changes:\n%s\n' \
      "$PX4_SOURCE_STATUS" >&2
    exit 65
  fi
fi
[[ -z "$(git -C "$PX4_PLUGIN_SOURCE" status --porcelain=v1)" ]]

LIVOX_CONFIGURE_COMMAND="/usr/bin/cmake -S $LIVOX_SOURCE -B $LIVOX_BUILD -DCATKIN_DEVEL_PREFIX=$DEVEL -DCMAKE_INSTALL_PREFIX=$CLEAN_WORKSPACE/install -DCATKIN_ENABLE_TESTING=OFF -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=RelWithDebInfo"
LIVOX_BUILD_COMMAND="/usr/bin/cmake --build $LIVOX_BUILD --target livox_laser_gazebo_plugins --parallel 2"
# shellcheck disable=SC2016
env -i \
  HOME="$BUILD_HOME" USER="${USER:-lu}" LOGNAME="${LOGNAME:-lu}" \
  LANG=C.UTF-8 LC_ALL=C.UTF-8 PATH="$SYSTEM_PATH" \
  TMPDIR="$BUILD_TMP" XDG_CACHE_HOME="$BUILD_CACHE" \
  CCACHE_DISABLE=1 PYTHONDONTWRITEBYTECODE=1 \
  /bin/bash --noprofile --norc -c \
  'set -eo pipefail
   source /opt/ros/noetic/setup.bash
   source "$1/setup.bash"
   set -u
   /usr/bin/cmake -S "$2" -B "$3" -DCATKIN_DEVEL_PREFIX="$1" -DCMAKE_INSTALL_PREFIX="$4/install" -DCATKIN_ENABLE_TESTING=OFF -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=RelWithDebInfo
   /usr/bin/cmake --build "$3" --target livox_laser_gazebo_plugins --parallel 2' \
  build-livox "$DEVEL" "$LIVOX_SOURCE" "$LIVOX_BUILD" "$CLEAN_WORKSPACE" \
  >"$EVIDENCE_ROOT/livox-plugin-build.log" 2>&1

COMPILER="$(/usr/bin/c++ --version)"
RECORD_RESUME_ARGUMENT=()
if ((RESUME_CURRENT_BUILD == 1)); then
  RECORD_RESUME_ARGUMENT+=(--resumed-current-clean-build)
fi
PYTHONPATH="$TOOLS_ROOT" /usr/bin/python3 \
  "$TOOLS_ROOT/bin/record_plugin_build.py" \
  --paper-root "$PAPER_ROOT" --repo-root "$REPO_ROOT" \
  --px4-root "$PX4_ROOT" --px4-plugin-source "$PX4_PLUGIN_SOURCE" \
  --clean-workspace "$CLEAN_WORKSPACE" \
  --output "$MANIFEST" --compiler "$COMPILER" \
  --px4-command "$PX4_COMMAND" \
  --livox-configure-command "$LIVOX_CONFIGURE_COMMAND" \
  --livox-build-command "$LIVOX_BUILD_COMMAND" \
  "${RECORD_RESUME_ARGUMENT[@]}"

printf 'plugin build manifest: %s\n' "$MANIFEST"
