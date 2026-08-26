#!/usr/bin/env python3
"""Run the exact paired 18-scenario M3.1 paper benchmark once."""

import argparse
import datetime
import json
import os
import pathlib
import shutil
import subprocess
import sys
import time


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
REPO = PACKAGE.parents[1]
SOURCE = PACKAGE / "src"
if str(SOURCE) not in sys.path:
    sys.path.insert(0, str(SOURCE))

from ground_aerial_benchmark.evidence import (  # noqa: E402
    EvidenceError,
    build_paper_matrix_manifest,
)
from ground_aerial_benchmark.paper_matrix_report import (  # noqa: E402
    render_paper_csv,
    render_paper_markdown,
)
from ground_aerial_benchmark.paper_metrics import (  # noqa: E402
    PaperMetricError,
    summarize_paper_benchmark,
)
from ground_aerial_benchmark.paper_scenarios import (  # noqa: E402
    load_paper_matrix,
    paper_strategy_trial_order,
)


GROUND = pathlib.Path(os.environ.get(
    "P450_GROUND_AUTHORITY", str(REPO / ".external" / "ground-authority")))
GROUND_COMMIT = "72bea5be3a5d7944ee7413ca2bdcdab51baf6400"
INTER_TRIAL_SETTLE_SECONDS = 5.0


def _git(root, *arguments):
    return subprocess.check_output(
        ["git", "-C", str(root)] + list(arguments), text=True).strip()


def _clean(root):
    return not _git(root, "status", "--porcelain=v1", "--untracked-files=all")


def _write_json(path, payload):
    path.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n",
                    encoding="utf-8")


def _trial_directory(ordinal, scenario_id, strategy):
    return "trials/{:02d}_{}_{}".format(ordinal, scenario_id, strategy)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    arguments = parser.parse_args()
    root = pathlib.Path(arguments.run_dir).resolve()
    if root.exists():
        raise ValueError("run directory already exists")
    if not _clean(REPO) or not _clean(GROUND):
        raise ValueError("source repositories must be clean")
    if _git(GROUND, "rev-parse", "HEAD") != GROUND_COMMIT:
        raise ValueError("Ground authority commit mismatch")

    matrix_path = PACKAGE / "config" / "paper_benchmark_matrix.yaml"
    matrix = load_paper_matrix(str(matrix_path))
    order = paper_strategy_trial_order(matrix)
    if len(order) != 36:
        raise ValueError("paper matrix order is not exactly 36")
    source = {
        "m3_git_head": _git(REPO, "rev-parse", "HEAD"),
        "m3_package_tree": _git(
            REPO, "rev-parse", "HEAD:Modules/ground_aerial_benchmark"),
        "ground_commit": GROUND_COMMIT,
        "ground_source_sha256": None,
        "started_utc": datetime.datetime.now(
            datetime.timezone.utc).isoformat(),
    }
    root.mkdir(parents=True)
    (root / "trials").mkdir()
    shutil.copy2(matrix_path, root / "paper_benchmark_matrix.yaml")
    log_path = root / "matrix.log"
    trials = []
    ordered_records = []
    single = PACKAGE / "scripts" / "run_m3_single.bash"

    with log_path.open("w", encoding="utf-8", buffering=1) as log:
        for ordinal, (scenario, strategy) in enumerate(order, 1):
            relative = _trial_directory(
                ordinal, scenario.scenario_id, strategy)
            trial_root = root / relative
            message = "trial {}/36 {} {}".format(
                ordinal, scenario.scenario_id, strategy)
            print(message, flush=True)
            log.write(message + "\n")
            command = [
                str(single), "--strategy", strategy,
                "--scenario-id", scenario.scenario_id,
                "--run-dir", str(trial_root), "--gui=false",
                "--matrix", str(matrix_path),
            ]
            completed = subprocess.run(
                command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True)
            log.write(completed.stdout)
            log.write("exit={}\n".format(completed.returncode))
            if completed.returncode != 0:
                _write_json(root / "matrix_failure.json", {
                    "ordinal": ordinal,
                    "scenario_id": scenario.scenario_id,
                    "strategy": strategy,
                    "exit_code": completed.returncode,
                    "command": command,
                })
                return 2
            manifest = json.loads(
                (trial_root / "manifest.json").read_text(encoding="utf-8"))
            if not manifest.get("evidence_complete"):
                raise EvidenceError("trial manifest is incomplete")
            result = json.loads(
                (trial_root / "result.json").read_text(encoding="utf-8"))
            trials.append(result)
            ordered_records.append(
                (scenario.scenario_id, strategy, relative))
            provenance = json.loads(
                (trial_root / "provenance.json").read_text(encoding="utf-8"))
            ground_hash = provenance["ground_source_sha256"]
            if source["ground_source_sha256"] is None:
                source["ground_source_sha256"] = ground_hash
            elif source["ground_source_sha256"] != ground_hash:
                raise EvidenceError("Ground hash changed inside matrix")
            if ordinal < len(order):
                log.write("inter_trial_settle_seconds={}\n".format(
                    INTER_TRIAL_SETTLE_SECONDS))
                time.sleep(INTER_TRIAL_SETTLE_SECONDS)

    summary = summarize_paper_benchmark(trials, matrix)
    source["finished_utc"] = datetime.datetime.now(
        datetime.timezone.utc).isoformat()
    summary["provenance"] = source
    _write_json(root / "trials.json", trials)
    _write_json(root / "summary.json", summary)
    (root / "comparison.csv").write_text(
        render_paper_csv(summary), encoding="utf-8")
    (root / "REPORT.md").write_text(
        render_paper_markdown(summary, trials), encoding="utf-8")
    manifest = build_paper_matrix_manifest(root, ordered_records, source)
    _write_json(root / "matrix-manifest.json", manifest)
    print(str(root), flush=True)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (EvidenceError, PaperMetricError, OSError, ValueError, KeyError,
            subprocess.CalledProcessError) as error:
        print("M31_MATRIX_REJECTED: {}".format(error), file=sys.stderr)
        raise SystemExit(2)
