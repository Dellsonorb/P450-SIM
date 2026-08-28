"""Pure pre-launch gates; these functions never start a process."""

from __future__ import annotations

import pathlib
from dataclasses import dataclass
from typing import Mapping, Sequence

from .paths import PathPolicy, audit_environment_paths


@dataclass(frozen=True)
class EnvironmentPreflightPolicy:
    required_keys: Sequence[str]
    forbidden_keys: Sequence[str]
    colon_path_keys: Sequence[str]
    scalar_path_keys: Sequence[str]
    path_policy: PathPolicy


def evaluate_environment_preflight(
        environment: Mapping[str, str],
        policy: EnvironmentPreflightPolicy):
    missing = sorted(
        key for key in policy.required_keys if not environment.get(key))
    forbidden = sorted(
        key for key in policy.forbidden_keys if key in environment)
    path_audit = audit_environment_paths(
        environment, colon_path_keys=policy.colon_path_keys,
        scalar_path_keys=policy.scalar_path_keys,
        policy=policy.path_policy)
    return {
        "complete": not missing and not forbidden and path_audit["complete"],
        "missing_required_keys": missing,
        "present_forbidden_keys": forbidden,
        "path_audit": path_audit,
    }


def require_unused_trial_directory(path: pathlib.Path) -> pathlib.Path:
    """Protect the exactly-once dynamic attempt from reuse or overwrite."""
    target = pathlib.Path(path)
    if target.exists() or target.is_symlink():
        raise FileExistsError(target)
    return target
