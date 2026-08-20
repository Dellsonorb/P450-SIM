#!/usr/bin/env bash
set -euo pipefail

workspace="${BUNKER_AUBO_WS:-/ws}"
source /opt/ros/melodic/setup.bash
"${workspace}/scripts/setup_vendor_ws.sh"
source "${workspace}/vendor_ws/devel/setup.bash"
cd "${workspace}"
catkin_make --source src/bunker_aubo_project
