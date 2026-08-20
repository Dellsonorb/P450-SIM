"""Deterministic CSV/Markdown rendering for a completed M3 matrix."""

import csv
import io


def _mean(group, field, component=None):
    value = group.get(field, {})
    if component is not None:
        value = value.get(component, {})
    return value.get("mean") if isinstance(value, dict) else None


def comparison_rows(summary):
    rows = []
    for difficulty in ("Easy", "Medium", "Hard"):
        for strategy in ("ground", "aerial"):
            group = summary["by_difficulty"][difficulty][strategy]
            rows.append({
                "difficulty": difficulty,
                "strategy": strategy,
                "trials": group["trial_count"],
                "initial_detection_rate": group["initial_detection_rate"],
                "coarse_xy_mean_m": _mean(
                    group, "coarse_pose_error", "xy"),
                "coarse_time_mean_s": _mean(
                    group, "coarse_perception_time"),
                "approach_rate": group["approach_rate"],
                "navigation_rate": group["navigation_rate"],
                "navigation_xy_mean_m": _mean(
                    group, "navigation_error", "xy"),
                "navigation_yaw_mean_rad": _mean(
                    group, "navigation_error", "yaw"),
                "refine_rate": group["refine_rate"],
                "refine_xy_mean_m": _mean(
                    group, "ground_refine_pose_error", "xy"),
                "planning_rate": group["planning_rate"],
                "grasp_rate": group["grasp_rate"],
                "end_to_end_rate": group["end_to_end_rate"],
                "total_time_mean_s": _mean(group, "total_task_time"),
                "p450_flight_time_mean_s": _mean(
                    group, "p450_flight_time"),
                "p450_flight_distance_mean_m": _mean(
                    group, "p450_flight_distance"),
            })
    return rows


def render_csv(summary):
    rows = comparison_rows(summary)
    stream = io.StringIO()
    writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
    return stream.getvalue()


def _percent(value):
    return "{:.0f}%".format(float(value) * 100.0)


def _number(value, digits=3):
    return "n/a" if value is None else ("{:.%df}" % digits).format(value)


def _representative_lines(trials):
    if not trials:
        return ["- No representative trial records supplied."]
    by_pair = {}
    for row in trials:
        by_pair.setdefault(row["scenario_id"], {})[row["strategy"]] = row
    lines = []
    for difficulty in ("Easy", "Medium", "Hard"):
        candidates = []
        for scenario_id, pair in by_pair.items():
            if set(pair) != {"ground", "aerial"}:
                continue
            ground, aerial = pair["ground"], pair["aerial"]
            if ground["difficulty"] != difficulty:
                continue
            gain = (int(aerial["end_to_end_success"]) -
                    int(ground["end_to_end_success"]))
            detection_gain = (int(aerial["initial_detection_success"]) -
                              int(ground["initial_detection_success"]))
            candidates.append((gain, detection_gain, scenario_id,
                               ground, aerial))
        if not candidates:
            continue
        _gain, _detection, scenario_id, ground, aerial = max(candidates)
        lines.append(
            "- {} `{}`: Ground detection/e2e={}/{}, "
            "Aerial detection/e2e={}/{}; Ground failure=`{}`, "
            "Aerial failure=`{}`.".format(
                difficulty, scenario_id,
                ground["initial_detection_success"],
                ground["end_to_end_success"],
                aerial["initial_detection_success"],
                aerial["end_to_end_success"],
                ground.get("failure_stage") or "none",
                aerial.get("failure_stage") or "none"))
    return lines


def render_markdown(summary, trials):
    lines = [
        "# M3 Ground-only vs P450-assisted benchmark",
        "",
        "Completed: {}/30 exact paired trials.".format(
            summary["completion_count"]),
        "",
        "| Difficulty | Strategy | Detect | Coarse XY mean (m) | "
        "Coarse time mean (s) | Nav | Refine | Grasp | E2E |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for row in comparison_rows(summary):
        lines.append(
            "| {difficulty} | {strategy} | {detect} | {xy} | {ctime} | "
            "{nav} | {refine} | {grasp} | {e2e} |".format(
                difficulty=row["difficulty"], strategy=row["strategy"],
                detect=_percent(row["initial_detection_rate"]),
                xy=_number(row["coarse_xy_mean_m"]),
                ctime=_number(row["coarse_time_mean_s"], 2),
                nav=_percent(row["navigation_rate"]),
                refine=_percent(row["refine_rate"]),
                grasp=_percent(row["grasp_rate"]),
                e2e=_percent(row["end_to_end_rate"])))
    lines.extend(["", "## Failure distribution", ""])
    for strategy in ("ground", "aerial"):
        failures = summary["failure_distribution"].get(strategy, {})
        rendered = ", ".join("{}={}".format(key, value)
                             for key, value in failures.items()) or "none"
        lines.append("- {}: {}".format(strategy, rendered))
    lines.extend(["", "## Representative pairs", ""])
    lines.extend(_representative_lines(trials))
    lines.extend([
        "",
        "## Conclusion",
        "",
        "Initial detection benefit: {}.".format(
            "YES" if summary["initial_detection_benefit"] else "NO"),
        "P450 task-level benefit: {}.".format(
            "YES" if summary["end_to_end_benefit"] else "NO"),
        "",
    ])
    return "\n".join(lines)
