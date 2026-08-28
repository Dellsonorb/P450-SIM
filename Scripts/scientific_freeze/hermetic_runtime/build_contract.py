"""Fail-closed contracts for clean, SSD-contained plugin build evidence."""

from __future__ import annotations

import hashlib
import pathlib
from typing import Any, Dict, Iterable, Mapping, Sequence


class BuildContractError(ValueError):
    """Raised when a requested build layout is not clean-root-contained."""


_PRODUCT_FIELDS = (
    "library",
    "source_path",
    "source_sha",
    "source_tree_git_sha",
    "build_target",
    "compiler",
    "command",
    "output_path",
    "output_sha256",
)


def _strict_directory(path: pathlib.Path, label: str) -> pathlib.Path:
    value = pathlib.Path(path)
    if value.is_symlink():
        raise BuildContractError(f"{label}_IS_SYMLINK:{value}")
    try:
        resolved = value.resolve(strict=True)
    except (FileNotFoundError, RuntimeError) as error:
        raise BuildContractError(f"{label}_MISSING:{value}") from error
    if not resolved.is_dir():
        raise BuildContractError(f"{label}_NOT_DIRECTORY:{resolved}")
    return resolved


def _within(path: pathlib.Path, root: pathlib.Path) -> bool:
    try:
        path.relative_to(root)
        return True
    except ValueError:
        return False


def validate_build_layout(
        paper_root: pathlib.Path,
        repo_root: pathlib.Path,
        px4_root: pathlib.Path,
        workspace_root: pathlib.Path) -> Dict[str, str]:
    """Resolve build roots and reject links or paths outside the paper SSD."""
    paper = _strict_directory(paper_root, "PAPER_ROOT")
    roots = {
        "repo_root": _strict_directory(repo_root, "REPO_ROOT"),
        "px4_root": _strict_directory(px4_root, "PX4_ROOT"),
        "workspace_root": _strict_directory(workspace_root, "WORKSPACE_ROOT"),
    }
    for label, resolved in roots.items():
        if not _within(resolved, paper):
            raise BuildContractError(
                f"{label.upper()}_OUTSIDE_PAPER_ROOT:{resolved}")
    return {"paper_root": str(paper),
            **{label: str(path) for label, path in roots.items()}}


def _sha256(path: pathlib.Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _path_hits_forbidden(text: str,
                         forbidden_roots: Sequence[pathlib.Path]) -> bool:
    return any(str(pathlib.Path(root)) in text for root in forbidden_roots)


def validate_build_manifest(
        manifest: Mapping[str, Any],
        paper_root: pathlib.Path,
        *,
        forbidden_roots: Iterable[pathlib.Path] = ()) -> Dict[str, Any]:
    """Validate product provenance against files that exist at audit time."""
    paper = pathlib.Path(paper_root).resolve(strict=True)
    forbidden = tuple(pathlib.Path(item) for item in forbidden_roots)
    failures = []
    reports = []

    if manifest.get("schema_version") != 1:
        failures.append("SCHEMA_VERSION_MISMATCH")
    if manifest.get("status") != "COMPLETE":
        failures.append("MANIFEST_NOT_COMPLETE")
    products = manifest.get("products")
    if not isinstance(products, list) or not products:
        failures.append("PRODUCTS_MISSING")
        products = []

    for index, product in enumerate(products):
        item_failures = []
        if not isinstance(product, Mapping):
            item_failures.append("PRODUCT_NOT_OBJECT")
            product = {}
        for field in _PRODUCT_FIELDS:
            if field not in product or product[field] in (None, "", []):
                item_failures.append(f"MISSING_FIELD:{field}")

        output = pathlib.Path(str(product.get("output_path", "")))
        source = pathlib.Path(str(product.get("source_path", "")))
        if output.is_symlink():
            item_failures.append("OUTPUT_IS_SYMLINK")
        try:
            resolved_output = output.resolve(strict=True)
        except (FileNotFoundError, RuntimeError):
            resolved_output = None
            item_failures.append("OUTPUT_MISSING")
        if resolved_output is not None:
            if not resolved_output.is_file():
                item_failures.append("OUTPUT_NOT_REGULAR_FILE")
            if not _within(resolved_output, paper):
                item_failures.append("OUTPUT_OUTSIDE_PAPER_ROOT")
            expected_sha = str(product.get("output_sha256", ""))
            if resolved_output.is_file() and _sha256(resolved_output) != expected_sha:
                item_failures.append("OUTPUT_SHA256_MISMATCH")

        try:
            resolved_source = source.resolve(strict=True)
        except (FileNotFoundError, RuntimeError):
            resolved_source = None
            item_failures.append("SOURCE_MISSING")
        if resolved_source is not None and not _within(resolved_source, paper):
            item_failures.append("SOURCE_OUTSIDE_PAPER_ROOT")

        command = product.get("command", [])
        if not isinstance(command, list) or not all(
                isinstance(value, str) for value in command):
            item_failures.append("COMMAND_INVALID")
            command_text = str(command)
        else:
            command_text = "\0".join(command)
        audited_text = "\0".join((
            str(output), str(source), command_text,
            str(product.get("compiler", "")),
        ))
        if _path_hits_forbidden(audited_text, forbidden):
            item_failures.append("FORBIDDEN_PATH_HIT")

        source_sha = str(product.get("source_sha", ""))
        tree_sha = str(product.get("source_tree_git_sha", ""))
        if source_sha and (len(source_sha) != 64 or any(
                char not in "0123456789abcdef" for char in source_sha)):
            item_failures.append("SOURCE_SHA_INVALID")
        if tree_sha and (len(tree_sha) != 40 or any(
                char not in "0123456789abcdef" for char in tree_sha)):
            item_failures.append("SOURCE_TREE_GIT_SHA_INVALID")

        for failure in item_failures:
            if failure not in failures:
                failures.append(failure)
        reports.append({
            "index": index,
            "library": product.get("library"),
            "failures": item_failures,
            "output_path": str(output),
        })

    return {
        "complete": not failures,
        "failures": failures,
        "product_count": len(products),
        "products": reports,
    }
