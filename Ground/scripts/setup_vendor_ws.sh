#!/usr/bin/env bash
set -euo pipefail

workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
vendor_src="${workspace_root}/vendor_ws/src"

mkdir -p "${vendor_src}"
ln -sfn ../../src/third_party/ugv_gazebo_sim/bunker/bunker_description \
  "${vendor_src}/bunker_description"
ln -sfn ../../src/third_party/aubo_robot_melodic/aubo_description \
  "${vendor_src}/aubo_description"
ln -sfn ../../src/third_party/scout_cobot_sim/dh_ag95_description \
  "${vendor_src}/dh_ag95_description"
ln -sfn ../../src/third_party/roboticsgroup_gazebo_plugins \
  "${vendor_src}/roboticsgroup_gazebo_plugins"

cd "${workspace_root}/vendor_ws"
catkin_make

# scout_cobot_sim's AG95 Xacro uses the historical "upatras" filename.
# The maintained Gazebo 9-compatible project builds the same plugin class
# under this newer filename, so expose the legacy soname without patching it.
ln -sfn libroboticsgroup_gazebo_mimic_joint_plugin.so \
  "${workspace_root}/vendor_ws/devel/lib/libroboticsgroup_upatras_gazebo_mimic_joint_plugin.so"
