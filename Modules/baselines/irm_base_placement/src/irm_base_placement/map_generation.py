"""Pure conversion from deterministic MoveIt IK probes to RBP samples."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Iterable


@dataclass(frozen=True)
class SampleSpec:
    identifier: str
    target_x: float
    target_y: float
    relative_tool_yaw: float


def clean_metadata_text(value) -> str:
    """Canonicalize version metadata returned by ROS/package tooling."""
    return str(value).strip()


def build_reachability_samples(
        specifications: Iterable[SampleSpec], seed_count: int,
        evaluate: Callable[[SampleSpec, int, str], tuple]):
    if isinstance(seed_count, bool) or int(seed_count) != seed_count or seed_count <= 0:
        raise ValueError("seed_count must be a positive integer")
    result = []
    for specification in specifications:
        complete = 0
        best_margin = 0.0
        for seed in range(int(seed_count)):
            pregrasp_ok, pregrasp_margin = evaluate(
                specification, seed, "pregrasp")
            if not pregrasp_ok:
                continue
            grasp_ok, grasp_margin = evaluate(specification, seed, "grasp")
            if not grasp_ok:
                continue
            complete += 1
            best_margin = max(
                best_margin, min(float(pregrasp_margin), float(grasp_margin)))
        if complete:
            result.append({
                "id": specification.identifier,
                "target_x": float(specification.target_x),
                "target_y": float(specification.target_y),
                "relative_tool_yaw": float(specification.relative_tool_yaw),
                "successful_seeds": complete,
                "tested_seeds": int(seed_count),
                "reachability": complete / float(seed_count),
                "joint_margin": best_margin,
            })
    return result
