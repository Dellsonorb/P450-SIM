"""Fail-closed path policy for a clean SSD paper runtime."""

from __future__ import annotations

import os
import pathlib
from dataclasses import dataclass
from typing import Iterable, Mapping, Sequence


def _resolved(path: pathlib.Path) -> pathlib.Path:
    return pathlib.Path(os.path.realpath(str(path)))


def _is_within(path: pathlib.Path, root: pathlib.Path) -> bool:
    try:
        path.relative_to(root)
        return True
    except ValueError:
        return False


@dataclass(frozen=True)
class PathPolicy:
    project_root: pathlib.Path
    system_roots: Sequence[pathlib.Path]
    forbidden_roots: Sequence[pathlib.Path]

    def __post_init__(self) -> None:
        object.__setattr__(self, "project_root", _resolved(self.project_root))
        object.__setattr__(
            self, "system_roots",
            tuple(_resolved(path) for path in self.system_roots))
        object.__setattr__(
            self, "forbidden_roots",
            tuple(_resolved(path) for path in self.forbidden_roots))

    @property
    def allowed_roots(self):
        return (self.project_root,) + tuple(self.system_roots)

    def inspect(self, raw_path: str):
        if raw_path == "":
            return {
                "raw": raw_path, "resolved": None, "allowed": False,
                "reason": "EMPTY_PATH_ENTRY",
            }
        path = pathlib.Path(raw_path).expanduser()
        if not path.is_absolute():
            return {
                "raw": raw_path, "resolved": None, "allowed": False,
                "reason": "RELATIVE_PATH",
            }
        resolved = _resolved(path)
        forbidden = next((root for root in self.forbidden_roots
                          if _is_within(resolved, root)), None)
        if forbidden is not None:
            return {
                "raw": raw_path, "resolved": str(resolved),
                "allowed": False, "reason": "FORBIDDEN_ROOT",
                "matched_root": str(forbidden),
            }
        allowed = next((root for root in self.allowed_roots
                        if _is_within(resolved, root)), None)
        if allowed is None:
            return {
                "raw": raw_path, "resolved": str(resolved),
                "allowed": False,
                "reason": "UNAPPROVED_ABSOLUTE_PATH",
            }
        return {
            "raw": raw_path, "resolved": str(resolved), "allowed": True,
            "reason": "ALLOWED", "matched_root": str(allowed),
        }


def audit_environment_paths(
        environment: Mapping[str, str], *,
        colon_path_keys: Iterable[str], scalar_path_keys: Iterable[str],
        policy: PathPolicy):
    """Audit selected environment variables without consulting host defaults."""
    keys = {}
    violations = []
    forbidden_hits = []
    colon_keys = tuple(colon_path_keys)
    scalar_keys = tuple(scalar_path_keys)
    for key in colon_keys + scalar_keys:
        if key not in environment:
            entries = []
            keys[key] = {"present": False, "entries": entries}
            continue
        raw_value = str(environment[key])
        raw_entries = raw_value.split(os.pathsep) if key in colon_keys else [raw_value]
        entries = []
        for index, raw_path in enumerate(raw_entries):
            item = dict(policy.inspect(raw_path))
            item.update({"key": key, "index": index})
            entries.append(item)
            if not item["allowed"]:
                violations.append(item)
                if item["reason"] == "FORBIDDEN_ROOT":
                    forbidden_hits.append(item)
        keys[key] = {
            "present": True,
            "raw": raw_value,
            "entries": entries,
        }
    return {
        "complete": not violations,
        "keys": keys,
        "violations": violations,
        "forbidden_hits": forbidden_hits,
        "policy": {
            "project_root": str(policy.project_root),
            "system_roots": [str(path) for path in policy.system_roots],
            "forbidden_roots": [str(path) for path in policy.forbidden_roots],
        },
    }
