"""One-way ground-truth information boundary and source inventory audit."""

from __future__ import annotations

import pathlib
import re
from dataclasses import dataclass
from typing import Any, Dict, Mapping, Sequence

import yaml


CATEGORIES = ("EGO_STATE", "PRE_TRIAL", "EVALUATOR", "FORBIDDEN")


class GroundTruthPolicyError(RuntimeError):
    """Raised when simulator truth crosses the scientific boundary."""


class InformationBoundary:
    """Small one-way lifecycle used by runtime and evaluator adapters."""

    _ORDER = {
        "BOOTSTRAP": 0,
        "PRE_TRIAL_VALIDATION": 1,
        "ROBOT_EXECUTION": 2,
        "EVALUATOR": 3,
    }

    def __init__(self) -> None:
        self.phase = "BOOTSTRAP"
        self.t0_ros_time = None

    def _advance(self, phase: str) -> None:
        if self._ORDER[phase] < self._ORDER[self.phase]:
            raise GroundTruthPolicyError(
                f"information boundary cannot return from {self.phase} to {phase}"
            )
        self.phase = phase

    def begin_pretrial(self) -> None:
        self._advance("PRE_TRIAL_VALIDATION")

    def mark_t0(self, ros_time: float) -> None:
        if self.phase != "PRE_TRIAL_VALIDATION":
            raise GroundTruthPolicyError("t0 requires PRE_TRIAL_VALIDATION")
        value = float(ros_time)
        if value < 0.0:
            raise GroundTruthPolicyError("t0 must be non-negative")
        self.t0_ros_time = value
        self._advance("ROBOT_EXECUTION")

    def begin_evaluator(self) -> None:
        if self.phase != "ROBOT_EXECUTION":
            raise GroundTruthPolicyError("evaluator requires ROBOT_EXECUTION")
        self._advance("EVALUATOR")

    def authorize(self, category: str, information: str) -> None:
        if category not in CATEGORIES:
            raise GroundTruthPolicyError(f"unknown category: {category}")
        if category == "FORBIDDEN":
            raise GroundTruthPolicyError(
                f"FORBIDDEN ground truth request: {information}"
            )
        if category == "EGO_STATE":
            return
        if category == "PRE_TRIAL" and self.phase != "PRE_TRIAL_VALIDATION":
            suffix = " after t0" if self.t0_ros_time is not None else ""
            raise GroundTruthPolicyError(
                f"PRE_TRIAL ground truth unavailable in {self.phase}{suffix}"
            )
        if category == "EVALUATOR" and self.phase != "EVALUATOR":
            raise GroundTruthPolicyError(
                "EVALUATOR ground truth requires explicit EVALUATOR phase"
            )


@dataclass(frozen=True)
class Consumer:
    identifier: str
    file: str
    node: str
    interface: str
    information: str
    category: str
    affects_decision: bool
    pattern: str
    active: bool


@dataclass(frozen=True)
class Inventory:
    scan_files: Sequence[str]
    consumers: Sequence[Consumer]


_DISCOVERY_PATTERNS = (
    ("/gazebo/model_states", re.compile(r"/gazebo/model_states")),
    ("/gazebo/get_model_state", re.compile(r"/gazebo/get_model_state")),
    ("/uav1/prometheus/ground_truth", re.compile(
        r"prometheus/ground_truth")),
    ("Gazebo WorldPose()", re.compile(r"\bWorldPose\s*\(")),
)


def load_inventory(path: pathlib.Path) -> Inventory:
    payload = yaml.safe_load(pathlib.Path(path).read_text(encoding="utf-8"))
    if not isinstance(payload, Mapping) or payload.get("schema_version") != 1:
        raise GroundTruthPolicyError("GT inventory schema_version must be 1")
    scan_files = payload.get("scan_files")
    entries = payload.get("consumers")
    if not isinstance(scan_files, list) or not isinstance(entries, list):
        raise GroundTruthPolicyError("GT inventory lists are required")
    consumers = []
    identifiers = set()
    for entry in entries:
        if not isinstance(entry, Mapping):
            raise GroundTruthPolicyError("GT consumer must be a mapping")
        required = {
            "id", "file", "node", "interface", "information", "category",
            "affects_decision", "pattern", "active",
        }
        if set(entry) != required:
            raise GroundTruthPolicyError("GT consumer fields are invalid")
        identifier = str(entry["id"])
        if identifier in identifiers:
            raise GroundTruthPolicyError(f"duplicate GT consumer: {identifier}")
        identifiers.add(identifier)
        if entry["category"] not in CATEGORIES:
            raise GroundTruthPolicyError(f"invalid GT category: {identifier}")
        if not isinstance(entry["affects_decision"], bool) or not isinstance(
                entry["active"], bool):
            raise GroundTruthPolicyError(f"invalid GT booleans: {identifier}")
        consumers.append(Consumer(
            identifier=identifier,
            file=str(entry["file"]),
            node=str(entry["node"]),
            interface=str(entry["interface"]),
            information=str(entry["information"]),
            category=str(entry["category"]),
            affects_decision=entry["affects_decision"],
            pattern=str(entry["pattern"]),
            active=entry["active"],
        ))
    return Inventory(tuple(str(item) for item in scan_files), tuple(consumers))


def audit_consumers(root: pathlib.Path, inventory: Inventory) -> Dict[str, Any]:
    root = pathlib.Path(root)
    declared = {}
    missing_declared = []
    for consumer in inventory.consumers:
        key = (consumer.file, consumer.pattern)
        declared.setdefault(key, []).append(consumer)
        path = root / consumer.file
        if not path.is_file() or consumer.pattern not in path.read_text(
                encoding="utf-8", errors="replace"):
            missing_declared.append(consumer.identifier)

    unclassified = []
    matches = []
    for relative in inventory.scan_files:
        path = root / relative
        if not path.is_file():
            unclassified.append({
                "file": relative,
                "line": None,
                "interface": "MISSING_ACTIVE_SOURCE",
                "text": "",
            })
            continue
        for line_number, line in enumerate(path.read_text(
                encoding="utf-8", errors="replace").splitlines(), 1):
            for interface, expression in _DISCOVERY_PATTERNS:
                if expression.search(line) is None:
                    continue
                matches.append({
                    "file": relative,
                    "line": line_number,
                    "interface": interface,
                    "text": line.strip(),
                })
                if not any(
                        consumer.pattern in line
                        for (file_name, _pattern), consumers in declared.items()
                        if file_name == relative
                        for consumer in consumers):
                    unclassified.append(matches[-1])

    active_forbidden = [
        consumer.identifier for consumer in inventory.consumers
        if consumer.active and consumer.category == "FORBIDDEN"
    ]
    return {
        "schema_version": 1,
        "matches": matches,
        "unclassified_matches": unclassified,
        "missing_declared_matches": sorted(missing_declared),
        "active_forbidden": active_forbidden,
        "active_forbidden_count": len(active_forbidden),
        "consumer_count": len(inventory.consumers),
    }


def render_markdown(inventory: Inventory, report: Mapping[str, Any]) -> str:
    """Render the machine-readable inventory without changing its meaning."""
    lines = [
        "# Ground-Truth Consumer Audit",
        "",
        "P450 and BUNKER self pose use the **simulation perfect "
        "ego-localization assumption**. The same EGO_STATE assumption applies "
        "to every benchmark method.",
        "",
        "| file/node | interface | information | category | affects decision? |",
        "|---|---|---|---|---|",
    ]
    for item in inventory.consumers:
        if not item.active:
            continue
        values = (
            f"`{item.file}` / `{item.node}`",
            f"`{item.interface}`",
            item.information.replace("|", "\\|"),
            item.category,
            "yes" if item.affects_decision else "no",
        )
        lines.append("| " + " | ".join(values) + " |")
    lines.extend((
        "",
        "FORBIDDEN consumer count: **{}**".format(
            int(report.get("active_forbidden_count", -1))),
        "",
        "Unclassified active-source matches: **{}**".format(
            len(report.get("unclassified_matches", ()))),
        "",
        "Missing declared matches: **{}**".format(
            len(report.get("missing_declared_matches", ()))),
        "",
    ))
    return "\n".join(lines)
