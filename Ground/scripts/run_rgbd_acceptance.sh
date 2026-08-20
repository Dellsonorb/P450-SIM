#!/usr/bin/env bash
set -euo pipefail

workspace="${BUNKER_AUBO_WS:-/ws}"
source /opt/ros/melodic/setup.bash
source "${workspace}/vendor_ws/devel/setup.bash"
source "${workspace}/devel/setup.bash"

if [[ -z "${DISPLAY:-}" ]]; then
  echo "RGB-D acceptance requires an X11/OpenGL display" >&2
  exit 2
fi

rostest bunker_aubo_gazebo camera_demo_config.test
rostest bunker_aubo_gazebo rgbd_camera.test
rostest brick_rgbd_perception perception_runtime.test
rostest brick_rgbd_perception pose_estimation_runtime.test
