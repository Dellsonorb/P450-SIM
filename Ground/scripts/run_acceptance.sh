#!/usr/bin/env bash
set -euo pipefail

workspace="${BUNKER_AUBO_WS:-/ws}"
source /opt/ros/melodic/setup.bash
source "${workspace}/vendor_ws/devel/setup.bash"
source "${workspace}/devel/setup.bash"
cd "${workspace}"

description="/tmp/bunker_aubo.urdf"
rosrun xacro xacro src/bunker_aubo_project/bunker_aubo_description/urdf/bunker_aubo.urdf.xacro |
  src/bunker_aubo_project/bunker_aubo_description/scripts/sanitize_urdf_names.py >"${description}"
check_urdf "${description}"

rostest bunker_aubo_description combined_description.test
rostest bunker_aubo_gazebo bunker_only.test
rostest bunker_aubo_gazebo aubo_only.test
rostest bunker_aubo_gazebo ag95_only.test
rostest bunker_aubo_gazebo combined_robot.test
rostest bunker_aubo_gazebo brick_world.test
rostest bunker_aubo_moveit_config moveit_config.test
rostest bunker_aubo_moveit_config moveit_execute.test
cmake --build "${workspace}/build" --target test_grasp_geometry
"${workspace}/devel/lib/brick_pick_demo/test_grasp_geometry"
"${workspace}/scripts/run_full_pick_5x.sh"
