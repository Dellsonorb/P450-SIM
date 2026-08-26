#!/usr/bin/env bash
# Source-only CI: no ROS master, Gazebo, PX4, or hardware is started.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${REPO_ROOT}"
export PYTHONDONTWRITEBYTECODE=1
CI_PYCACHE_ROOT="$(mktemp -d "${TMPDIR:-/tmp}/p450-ci-pycache.XXXXXX")"
export PYTHONPYCACHEPREFIX="${CI_PYCACHE_ROOT}"
cleanup_ci_cache() {
  find "${CI_PYCACHE_ROOT}" -depth -delete
}
trap cleanup_ci_cache EXIT
export PYTHONPATH="${REPO_ROOT}/Modules/paper_benchmark/src:${REPO_ROOT}/Modules/baselines/irm_base_placement/src:${REPO_ROOT}/Modules/aerial_ground_bridge/src:${REPO_ROOT}/Modules/ground_aerial_benchmark/src:${REPO_ROOT}/Modules/system_baseline_freeze/src:${REPO_ROOT}/Modules/task_aware_approach/src:${REPO_ROOT}/Modules/aerial_traversability/src:${REPO_ROOT}/Modules/brick_aerial_perception/src"

python3 tests/test_release_layout.py
for suite in \
    Modules/paper_benchmark/test \
    Modules/baselines/irm_base_placement/test \
    Modules/brick_aerial_perception/test \
    Modules/aerial_ground_bridge/test \
    Modules/task_aware_approach/test \
    Modules/aerial_traversability/test \
    Modules/system_baseline_freeze/test \
    Modules/ground_aerial_benchmark/test; do
  python3 -m unittest discover -s "${suite}" -p 'test_*.py'
done

find Modules Ground/docker Scripts -type f \( -name '*.bash' -o -name '*.sh' \) \
  -not -path '*/docs/*' -print0 |
  while IFS= read -r -d '' script; do bash -n "${script}"; done

python3 - <<'PY'
import pathlib
import xml.etree.ElementTree as ET
import yaml

root = pathlib.Path.cwd()
packages = (
    "Modules/paper_benchmark", "Modules/baselines/irm_base_placement",
    "Modules/brick_aerial_perception", "Modules/aerial_ground_bridge",
    "Modules/task_aware_approach", "Modules/aerial_traversability",
    "Modules/system_baseline_freeze", "Modules/ground_aerial_benchmark")
for package in packages:
    base = root / package
    for path in list((base / "src").rglob("*.py")) + list(
            (base / "scripts").glob("*.py")):
        compile(path.read_text(encoding="utf-8"), str(path), "exec")
    for path in list((base / "config").glob("*.yaml")) + list(
            (base / "config").glob("*.yml")):
        yaml.safe_load(path.read_text(encoding="utf-8"))
    for path in list((base / "launch").glob("*.launch")) + [base / "package.xml"]:
        if path.is_file():
            ET.parse(str(path))
print("static syntax: PASS")
PY

git diff --check
