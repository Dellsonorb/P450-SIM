#!/usr/bin/env bash
set -euo pipefail

workspace="${BUNKER_AUBO_WS:-/ws}"
source /opt/ros/melodic/setup.bash
source "${workspace}/vendor_ws/devel/setup.bash"
source "${workspace}/devel/setup.bash"

passed=0
for trial in 1 2 3 4 5; do
  log="/tmp/bunker_aubo_full_pick_${trial}.log"
  echo "[full-pick] trial ${trial}/5"
  if timeout 130s rostest brick_pick_demo full_pick.test >"${log}" 2>&1 &&
     grep -q '\[SUCCESS\] brick pick and lift completed' "${log}" &&
     grep -q 'RESULT: SUCCESS' "${log}"; then
    passed=$((passed + 1))
    echo "[full-pick] trial ${trial}: PASS"
  else
    echo "[full-pick] trial ${trial}: FAIL (${log})"
    tail -100 "${log}"
  fi
done

echo "[full-pick] result: ${passed}/5"
test "${passed}" -eq 5
