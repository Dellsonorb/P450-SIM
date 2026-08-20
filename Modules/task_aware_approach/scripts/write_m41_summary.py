#!/usr/bin/env python3
"""Write the non-statistical paired M4.1 directional-benefit summary."""

import argparse
import json
import pathlib
import sys


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
SOURCE = PACKAGE / "src"
if str(SOURCE) not in sys.path:
    sys.path.insert(0, str(SOURCE))

from task_aware_approach.benefit_smoke import evaluate_benefit  # noqa: E402


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", required=True)
    arguments = parser.parse_args()
    root = pathlib.Path(arguments.run_dir).resolve()
    index = json.loads((root / "trial-index.json").read_text(encoding="utf-8"))
    trials = []
    for item in index["trials"]:
        path = root / item["relative_run_dir"] / "manifest.json"
        if not path.is_file():
            raise SystemExit("missing paired manifest: " + str(path))
        trials.append(json.loads(path.read_text(encoding="utf-8")))
    summary = evaluate_benefit(trials)
    summary["trial_count"] = len(trials)
    summary["trials"] = trials
    (root / "summary.json").write_text(
        json.dumps(summary, indent=2, sort_keys=True) + "\n",
        encoding="utf-8")
    print(json.dumps(summary, indent=2, sort_keys=True))
    return 0 if summary["directional_benefit"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
