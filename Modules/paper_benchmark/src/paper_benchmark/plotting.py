"""Small publication-oriented plots generated only from analysis tables."""

from __future__ import annotations

import csv
import hashlib
import json
import math
import pathlib
from collections import Counter, defaultdict

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from .analysis import STAGES, wilson_interval


METHOD_ORDER = (
    "ground_only", "pose_only_uav", "aerial_bev", "rbp", "task_aware",
)
FAMILY_ORDER = ("O0T0", "O1T0", "O0T1", "O1T1", "T2")


def _rows(path):
    with pathlib.Path(path).open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def _true(value):
    return str(value).strip().lower() == "true"


def _number(value):
    try:
        parsed = float(value)
    except (TypeError, ValueError):
        return None
    return parsed if math.isfinite(parsed) else None


def _methods(rows):
    found = {row["method"] for row in rows if row.get("method")}
    return [name for name in METHOD_ORDER if name in found] + sorted(
        found - set(METHOD_ORDER))


def _save(fig, output, stem, artifacts):
    for extension in ("pdf", "png"):
        path = output / f"{stem}.{extension}"
        fig.savefig(path, bbox_inches="tight", dpi=220)
        artifacts[path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
    plt.close(fig)


def _e2e(rows, output, artifacts):
    methods = _methods(rows)
    rates, lower, upper = [], [], []
    for method in methods:
        values = [row for row in rows if row["method"] == method and
                  row.get("e2e_success")]
        successes = sum(_true(row["e2e_success"]) for row in values)
        rate = successes / len(values) if values else 0.0
        low, high = wilson_interval(successes, len(values))
        rates.append(rate)
        lower.append(rate - (low or 0.0))
        upper.append((high or 0.0) - rate)
    fig, axis = plt.subplots(figsize=(7.2, 4.0))
    axis.bar(methods, rates, yerr=[lower, upper], capsize=3, color="#4472C4")
    axis.set_ylabel("E2E success rate")
    axis.set_ylim(0.0, 1.05)
    axis.tick_params(axis="x", rotation=20)
    axis.grid(axis="y", alpha=0.25)
    _save(fig, output, "e2e_success", artifacts)


def _funnel(rows, output, artifacts):
    methods = _methods(rows)
    fig, axis = plt.subplots(figsize=(8.3, 4.4))
    width = 0.8 / max(1, len(methods))
    x = list(range(len(STAGES)))
    for index, method in enumerate(methods):
        subset = [row for row in rows if row["method"] == method]
        rates = []
        for stage in STAGES[:-1]:
            values = [row[stage + "_success"] for row in subset
                      if row.get(stage + "_success")]
            rates.append(sum(_true(value) for value in values) /
                         len(values) if values else 0.0)
        offsets = [value - 0.4 + width * (index + 0.5) for value in x[:-1]]
        axis.bar(offsets, rates, width=width, label=method)
    axis.set_xticks(x[:-1], [stage.title() for stage in STAGES[:-1]],
                    rotation=20)
    axis.set_ylim(0.0, 1.05)
    axis.set_ylabel("Success rate")
    axis.grid(axis="y", alpha=0.25)
    if methods:
        axis.legend(fontsize=8, ncol=2)
    _save(fig, output, "stage_funnel", artifacts)


def _families(rows, output, artifacts):
    methods = _methods(rows)
    present = {row.get("scenario_family") for row in rows}
    families = [name for name in FAMILY_ORDER if name in present]
    fig, axis = plt.subplots(figsize=(8.0, 4.2))
    width = 0.8 / max(1, len(methods))
    for index, method in enumerate(methods):
        rates = []
        for family in families:
            values = [row for row in rows if row["method"] == method and
                      row.get("scenario_family") == family and
                      row.get("e2e_success")]
            rates.append(sum(_true(row["e2e_success"]) for row in values) /
                         len(values) if values else 0.0)
        positions = [value - 0.4 + width * (index + 0.5)
                     for value in range(len(families))]
        axis.bar(positions, rates, width=width, label=method)
    axis.set_xticks(range(len(families)), families)
    axis.set_ylim(0.0, 1.05)
    axis.set_ylabel("E2E success rate")
    axis.grid(axis="y", alpha=0.25)
    if methods:
        axis.legend(fontsize=8, ncol=2)
    _save(fig, output, "scenario_family_success", artifacts)


def _failures(rows, output, artifacts):
    methods = _methods(rows)
    stages = sorted({row.get("failure_stage") for row in rows
                     if row.get("failure_stage")})
    fig, axis = plt.subplots(figsize=(7.5, 4.2))
    bottoms = [0] * len(methods)
    if stages:
        for stage in stages:
            values = [sum(1 for row in rows if row["method"] == method and
                          row.get("failure_stage") == stage)
                      for method in methods]
            axis.bar(methods, values, bottom=bottoms, label=stage)
            bottoms = [left + right for left, right in zip(bottoms, values)]
        axis.legend(fontsize=8)
    else:
        axis.text(0.5, 0.5, "No scientific task failures",
                  ha="center", va="center", transform=axis.transAxes)
    axis.set_ylabel("Failure count")
    axis.tick_params(axis="x", rotation=20)
    axis.grid(axis="y", alpha=0.25)
    _save(fig, output, "failure_distribution", artifacts)


def _cost(rows, output, artifacts):
    methods = _methods(rows)
    fields = (
        ("task_time", "Task time (s)"),
        ("path_length", "Path length (m)"),
        ("approach_selection_time", "Approach selection (s)"),
        ("candidate_count", "Candidate evaluations"),
    )
    fig, axes = plt.subplots(2, 2, figsize=(9.0, 6.3))
    for axis, (field, label) in zip(axes.flat, fields):
        means = []
        for method in methods:
            values = [_number(row.get(field)) for row in rows
                      if row["method"] == method]
            values = [value for value in values if value is not None]
            means.append(sum(values) / len(values) if values else 0.0)
        axis.bar(methods, means, color="#70AD47")
        axis.set_ylabel(label)
        axis.tick_params(axis="x", rotation=25, labelsize=8)
        axis.grid(axis="y", alpha=0.25)
    fig.tight_layout()
    _save(fig, output, "task_cost", artifacts)


def generate_plots(analysis_dir, output_dir):
    analysis = pathlib.Path(analysis_dir)
    output = pathlib.Path(output_dir)
    output.mkdir(parents=True, exist_ok=True)
    summary = [row for row in _rows(analysis / "summary.csv")
               if _true(row.get("included_in_scientific_stats"))]
    artifacts = {}
    _e2e(summary, output, artifacts)
    _funnel(summary, output, artifacts)
    _families(summary, output, artifacts)
    _failures(summary, output, artifacts)
    _cost(summary, output, artifacts)
    manifest = {
        "schema_version": 1,
        "source": str((analysis / "summary.csv").resolve()),
        "included_trial_count": len(summary),
        "artifacts": artifacts,
    }
    (output / "plot_manifest.json").write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n",
        encoding="utf-8")
    return manifest
