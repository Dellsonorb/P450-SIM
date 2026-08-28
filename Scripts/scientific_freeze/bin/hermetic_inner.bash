#!/usr/bin/env bash
# shellcheck disable=SC1090,SC1091
set -euo pipefail
# This shell is entered only via: bash --noprofile --norc with a constructed
# env-i-equivalent environment.
if [[ "${1:-}" == "--" ]]; then
  shift
fi
test -n "${P450_HERMETIC_CLEAN_DEVEL:-}"
test -n "${P450_HERMETIC_TOOLS_ROOT:-}"
# ROS/catkin's generated setup fragments read optional variables without
# `${name:-}` guards and therefore are not nounset-safe.  Keep `-e` and
# `pipefail`, relax only nounset while sourcing the two exact allow-listed
# setup files, then restore it before executing any project code.
set +u
source /opt/ros/noetic/setup.bash
source "${P450_HERMETIC_CLEAN_DEVEL}/setup.bash" --extend
set -u
exec /usr/bin/python3 \
  "${P450_HERMETIC_TOOLS_ROOT}/bin/run_hermetic_benchmark.py" "$@"
