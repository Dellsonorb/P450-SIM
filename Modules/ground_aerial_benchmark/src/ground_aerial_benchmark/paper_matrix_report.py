"""Deterministic CSV and Markdown reports for M3.1."""

import csv
import io

from ground_aerial_benchmark.paper_scenarios import CONDITIONS


def _mean(group, field, component=None):
    value = group.get(field, {})
    if component is not None:
        value = value.get(component, {})
    return value.get("mean") if isinstance(value, dict) else None


def _conditional_rate(group, field):
    return group.get(field, {}).get("rate")


def paper_comparison_rows(summary):
    rows = []
    for condition in CONDITIONS:
        for strategy in ("ground", "aerial"):
            group = summary["by_condition"][condition][strategy]
            rows.append({
                "condition": condition,
                "strategy": strategy,
                "trials": group["trial_count"],
                "initial_detection_rate": group["initial_detection_rate"],
                "coarse_xy_mean_m": _mean(
                    group, "coarse_pose_error", "xy"),
                "coarse_time_mean_s": _mean(
                    group, "coarse_perception_time"),
                "approach_rate": group["approach_rate"],
                "navigation_rate": group["navigation_rate"],
                "nav_given_coarse_rate": _conditional_rate(
                    group, "navigation_given_valid_coarse"),
                "navigation_xy_mean_m": _mean(
                    group, "navigation_error", "xy"),
                "navigation_yaw_mean_rad": _mean(
                    group, "navigation_error", "yaw"),
                "refine_rate": group["refine_rate"],
                "refine_xy_mean_m": _mean(
                    group, "ground_refine_pose_error", "xy"),
                "planning_rate": group["planning_rate"],
                "grasp_rate": group["grasp_rate"],
                "grasp_given_refine_rate": _conditional_rate(
                    group, "grasp_given_successful_refine"),
                "end_to_end_rate": group["end_to_end_rate"],
                "total_time_mean_s": _mean(group, "total_task_time"),
                "p450_flight_time_mean_s": _mean(
                    group, "p450_flight_time"),
                "p450_flight_distance_mean_m": _mean(
                    group, "p450_flight_distance"),
            })
    return rows


def render_paper_csv(summary):
    rows = paper_comparison_rows(summary)
    stream = io.StringIO()
    writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
    return stream.getvalue()


def _percent(value):
    return "n/a" if value is None else "{:.0f}%".format(float(value) * 100.0)


def _number(value, digits=3):
    return "n/a" if value is None else ("{:.%df}" % digits).format(value)


def _representative_lines(trials):
    if not trials:
        return ["- No representative trial records supplied."]
    pairs = {}
    for row in trials:
        pairs.setdefault(row["scenario_id"], {})[row["strategy"]] = row
    lines = []
    for condition in CONDITIONS:
        candidates = []
        for scenario_id, pair in pairs.items():
            if set(pair) != {"ground", "aerial"}:
                continue
            ground = pair["ground"]
            aerial = pair["aerial"]
            if ground["difficulty"] != condition:
                continue
            candidates.append((
                int(aerial["end_to_end_success"]) -
                int(ground["end_to_end_success"]),
                int(aerial["initial_detection_success"]) -
                int(ground["initial_detection_success"]),
                scenario_id, ground, aerial,
            ))
        if not candidates:
            continue
        _e2e, _detect, scenario_id, ground, aerial = max(candidates)
        lines.append(
            "- {} `{}`: Ground detection/e2e={}/{}, Aerial "
            "detection/e2e={}/{}; Ground failure=`{}`, Aerial failure=`{}`."
            .format(
                condition, scenario_id,
                ground["initial_detection_success"],
                ground["end_to_end_success"],
                aerial["initial_detection_success"],
                aerial["end_to_end_success"],
                ground.get("failure_stage") or "none",
                aerial.get("failure_stage") or "none"))
    return lines


def render_paper_markdown(summary, trials):
    lines = [
        "# M3.1 O/T-decoupled Ground vs P450 benchmark",
        "",
        "Completed: {}/36 exact paired trials.".format(
            summary["completion_count"]),
        "",
        "| Condition | Strategy | Detect | Approach | Nav | Refine | "
        "Grasp | E2E | P(Nav|coarse) | P(Grasp|refine) | "
        "Coarse XY mean (m) | Total mean (s) |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for row in paper_comparison_rows(summary):
        lines.append(
            "| {condition} | {strategy} | {detect} | {approach} | {nav} | "
            "{refine} | {grasp} | {e2e} | {nav_cond} | {grasp_cond} | "
            "{xy} | {total} |".format(
                condition=row["condition"], strategy=row["strategy"],
                detect=_percent(row["initial_detection_rate"]),
                approach=_percent(row["approach_rate"]),
                nav=_percent(row["navigation_rate"]),
                refine=_percent(row["refine_rate"]),
                grasp=_percent(row["grasp_rate"]),
                e2e=_percent(row["end_to_end_rate"]),
                nav_cond=_percent(row["nav_given_coarse_rate"]),
                grasp_cond=_percent(row["grasp_given_refine_rate"]),
                xy=_number(row["coarse_xy_mean_m"]),
                total=_number(row["total_time_mean_s"], 2)))
    lines.extend(["", "## Failure distribution", ""])
    for condition in CONDITIONS:
        for strategy in ("ground", "aerial"):
            failures = summary["failure_distribution"][condition][strategy]
            rendered = ", ".join(
                "{}={}".format(key, value)
                for key, value in failures.items()) or "none"
            lines.append("- {} {}: {}".format(
                condition, strategy, rendered))
    lines.extend(["", "## Representative pairs", ""])
    lines.extend(_representative_lines(trials))
    lines.extend([
        "", "## Measured conclusions", "",
        "O1T0 task-level benefit: {}.".format(
            "YES" if summary["o1t0_task_benefit"] else "NO"),
        "T1 pose-only insufficiency observed: {}.".format(
            "YES" if summary["t1_pose_only_insufficient"] else "NO"),
        "",
    ])
    return "\n".join(lines)
