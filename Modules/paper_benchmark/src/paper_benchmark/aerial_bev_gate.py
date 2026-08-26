"""Pure policy for the one-candidate Aerial-BEV paper baseline."""

from __future__ import annotations

import copy
import math
from dataclasses import dataclass
from typing import Any, Mapping, Optional, Tuple


class AerialGateError(ValueError):
    """Invalid evidence is a fail-closed infrastructure input."""


@dataclass(frozen=True)
class AerialGateDecision:
    forward_goal: bool
    reason: str
    candidate_count: int
    ranking_enabled: bool
    evidence: Mapping[str, Any]


def _count(document: Mapping[str, Any], name: str) -> int:
    value = document.get(name)
    if isinstance(value, bool):
        raise AerialGateError(name + " is not an integer")
    try:
        parsed = int(value)
    except (TypeError, ValueError, OverflowError) as exc:
        raise AerialGateError(name + " is not an integer") from exc
    if parsed != value or parsed < 0:
        raise AerialGateError(name.replace("_cell_count", "") +
                              " cell count is invalid")
    return parsed


def decide_aerial_gate(evidence: Mapping[str, Any]) -> AerialGateDecision:
    """Apply occupied hard-gate semantics without candidate generation."""
    if not isinstance(evidence, Mapping):
        raise AerialGateError("evidence is not a mapping")
    hard_reject = evidence.get("hard_reject")
    if not isinstance(hard_reject, bool):
        raise AerialGateError("hard_reject is missing or invalid")
    reason = str(evidence.get("reason", ""))
    occupied = _count(evidence, "occupied_cell_count")
    _count(evidence, "free_cell_count")
    _count(evidence, "unknown_cell_count")
    adjustment = evidence.get("aerial_adjustment")
    if adjustment is not None:
        if isinstance(adjustment, bool):
            raise AerialGateError("aerial_adjustment is invalid")
        try:
            adjustment = float(adjustment)
        except (TypeError, ValueError, OverflowError) as exc:
            raise AerialGateError("aerial_adjustment is invalid") from exc
        if not math.isfinite(adjustment):
            raise AerialGateError("aerial_adjustment is invalid")
    if hard_reject != (occupied > 0):
        raise AerialGateError("occupied hard-gate contract is inconsistent")
    expected_reason = "AERIAL_OCCUPIED" if hard_reject else "AERIAL_CLEAR"
    if reason != expected_reason:
        raise AerialGateError("aerial evidence reason is inconsistent")
    return AerialGateDecision(
        forward_goal=not hard_reject,
        reason=reason,
        candidate_count=1,
        ranking_enabled=False,
        evidence=copy.deepcopy(dict(evidence)),
    )


def bind_status_to_source_key(
        status: Mapping[str, Any],
        source_key: Optional[Tuple[int, int, int]]) -> Mapping[str, Any]:
    """Bind terminal approach status to the coarse pose used by M5 handoff."""
    if not isinstance(status, Mapping) or not str(status.get("state", "")):
        raise AerialGateError("approach status is invalid")
    document = copy.deepcopy(dict(status))
    if document["state"] != "ARRIVED":
        return document
    if not isinstance(source_key, tuple) or len(source_key) != 3:
        raise AerialGateError("source key is unavailable")
    try:
        secs, nsecs, seq = (int(value) for value in source_key)
    except (TypeError, ValueError, OverflowError) as exc:
        raise AerialGateError("source key is invalid") from exc
    if secs < 0 or not 0 <= nsecs < 1_000_000_000 or seq < 0:
        raise AerialGateError("source key is invalid")
    document.update({
        "measurement_stamp_secs": secs,
        "measurement_stamp_nsecs": nsecs,
        "source_seq": seq,
    })
    return document
