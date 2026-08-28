#!/usr/bin/env bash
# Versioned producer/logging boundary for a separately authorized future smoke.
# This script does not grant authorization and is not invoked in this repair.
set -euo pipefail

LOG_PATH=""
STATUS_PATH=""
while (($#)); do
  case "$1" in
    --operator-log) LOG_PATH="$2"; shift 2 ;;
    --status-json) STATUS_PATH="$2"; shift 2 ;;
    --) shift; break ;;
    *) printf 'unknown argument: %s\n' "$1" >&2; exit 64 ;;
  esac
done

[[ -n "$LOG_PATH" && -n "$STATUS_PATH" && $# -gt 0 ]] || {
  printf 'usage: %s --operator-log PATH --status-json PATH -- COMMAND...\n' \
    "$0" >&2
  exit 64
}
[[ ! -e "$LOG_PATH" && ! -e "$STATUS_PATH" ]]
mkdir -p "$(dirname "$LOG_PATH")" "$(dirname "$STATUS_PATH")"

set +e
"$@" 2>&1 | /usr/bin/tee "$LOG_PATH"
pipeline_rc=("${PIPESTATUS[@]}")
set -e

if ((${#pipeline_rc[@]} != 2)); then
  printf 'unexpected pipeline status count: %s\n' "${#pipeline_rc[@]}" >&2
  exit 70
fi
producer_rc="${pipeline_rc[0]}"
tee_rc="${pipeline_rc[1]}"
if ((producer_rc != 0)); then
  final_rc="$producer_rc"
elif ((tee_rc != 0)); then
  final_rc="$tee_rc"
else
  final_rc=0
fi

temporary="$(mktemp --tmpdir="$(dirname "$STATUS_PATH")" \
  ".$(basename "$STATUS_PATH").XXXXXX")"
printf '{\n  "producer_rc": %d,\n  "tee_rc": %d,\n  "final_rc": %d\n}\n' \
  "$producer_rc" "$tee_rc" "$final_rc" >"$temporary"
chmod 0644 "$temporary"
mv -T "$temporary" "$STATUS_PATH"
exit "$final_rc"
