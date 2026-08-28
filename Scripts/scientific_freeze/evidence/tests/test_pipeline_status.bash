#!/usr/bin/env bash
set -euo pipefail

SCRIPT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../operator" && pwd -P)/run_one_paper_smoke_v2.bash"
TEMP_ROOT="$(mktemp -d)"
trap 'rm -rf -- "$TEMP_ROOT"' EXIT

set +e
"$SCRIPT" --operator-log "$TEMP_ROOT/fail.log" \
  --status-json "$TEMP_ROOT/fail.json" -- \
  /bin/bash --noprofile --norc -c 'printf "producer failed\n"; exit 23'
fail_rc=$?
set -e
[[ "$fail_rc" -eq 23 ]]
/usr/bin/python3 - "$TEMP_ROOT/fail.json" <<'PY'
import json, sys
value = json.load(open(sys.argv[1], encoding="utf-8"))
assert value == {"producer_rc": 23, "tee_rc": 0, "final_rc": 23}, value
PY

"$SCRIPT" --operator-log "$TEMP_ROOT/pass.log" \
  --status-json "$TEMP_ROOT/pass.json" -- \
  /bin/bash --noprofile --norc -c 'printf "producer passed\n"; exit 0'
/usr/bin/python3 - "$TEMP_ROOT/pass.json" <<'PY'
import json, sys
value = json.load(open(sys.argv[1], encoding="utf-8"))
assert value == {"producer_rc": 0, "tee_rc": 0, "final_rc": 0}, value
PY

mkdir "$TEMP_ROOT/read-only"
chmod 0555 "$TEMP_ROOT/read-only"
set +e
"$SCRIPT" --operator-log "$TEMP_ROOT/read-only/tee-fail.log" \
  --status-json "$TEMP_ROOT/tee-fail.json" -- /bin/true
tee_fail_rc=$?
set -e
[[ "$tee_fail_rc" -ne 0 ]]
/usr/bin/python3 - "$TEMP_ROOT/tee-fail.json" <<'PY'
import json, sys
value = json.load(open(sys.argv[1], encoding="utf-8"))
assert value["producer_rc"] == 0, value
assert value["tee_rc"] != 0, value
assert value["final_rc"] == value["tee_rc"], value
PY
chmod 0755 "$TEMP_ROOT/read-only"

printf 'pipeline status tests: PASS\n'
