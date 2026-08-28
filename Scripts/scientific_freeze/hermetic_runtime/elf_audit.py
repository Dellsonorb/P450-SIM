"""ELF dependency and historical-path auditing for runtime plugins."""

from __future__ import annotations

import json
import pathlib
import re
import subprocess
from typing import Any, Callable, Dict, Iterable, List, Sequence

from .atomic import atomic_write_json


CommandRunner = Callable[[Sequence[str]], str]


def _run(command: Sequence[str]) -> str:
    completed = subprocess.run(
        list(command), check=False, stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT, text=True, timeout=30)
    if completed.returncode != 0:
        raise RuntimeError(
            f"command failed ({completed.returncode}): {command}: "
            f"{completed.stdout}")
    return completed.stdout


def _within(path: pathlib.Path, root: pathlib.Path) -> bool:
    try:
        path.relative_to(root)
        return True
    except ValueError:
        return False


def _deduplicate(values: Iterable[str]) -> List[str]:
    result = []
    for value in values:
        if value not in result:
            result.append(value)
    return result


def _dynamic_paths(output: str) -> Dict[str, List[str]]:
    needed = re.findall(r"\(NEEDED\).*?\[([^\]]+)\]", output)
    paths = []
    for match in re.findall(
            r"\((?:RPATH|RUNPATH)\).*?\[(.*?)\]", output):
        paths.extend(value for value in match.split(":") if value)
    return {"needed": needed, "search_paths": paths}


def _ldd(output: str) -> Dict[str, List[str]]:
    not_found = re.findall(r"^\s*(\S+)\s+=>\s+not found\s*$", output,
                           flags=re.MULTILINE)
    resolved = re.findall(r"^\s*\S+\s+=>\s+(/\S+)\s+\(0x[0-9a-fA-F]+\)",
                          output, flags=re.MULTILINE)
    resolved.extend(re.findall(
        r"^\s*(/\S+)\s+\(0x[0-9a-fA-F]+\)", output,
        flags=re.MULTILINE))
    return {"not_found": not_found, "resolved_paths": resolved}


def audit_shared_library(
        library: pathlib.Path, paper_root: pathlib.Path, *,
        forbidden_roots: Iterable[pathlib.Path] = (),
        runner: CommandRunner = _run) -> Dict[str, Any]:
    """Audit one shared object with fixed system tools and fail closed."""
    path = pathlib.Path(library)
    resolved = path.resolve(strict=True)
    paper = pathlib.Path(paper_root).resolve(strict=True)
    forbidden = tuple(pathlib.Path(item) for item in forbidden_roots)
    file_output = runner(("/usr/bin/file", "-L", str(resolved)))
    header_output = runner(("/usr/bin/readelf", "-h", str(resolved)))
    dynamic_output = runner(("/usr/bin/readelf", "-d", str(resolved)))
    ldd_output = runner(("/usr/bin/ldd", str(resolved)))
    dynamic = _dynamic_paths(dynamic_output)
    dependencies = _ldd(ldd_output)
    failures = []

    if not all(token in file_output for token in (
            "ELF 64-bit LSB shared object", "x86-64")):
        failures.append("NOT_X86_64_ELF_SHARED_OBJECT")
    if not all(token in header_output for token in (
            "Class:", "ELF64", "Type:", "DYN", "Machine:",
            "Advanced Micro Devices X86-64")):
        failures.append("ELF_HEADER_CONTRACT_MISMATCH")
    if dependencies["not_found"]:
        failures.append("LDD_NOT_FOUND")

    audit_paths = dynamic["search_paths"] + dependencies["resolved_paths"]
    forbidden_hits = _deduplicate(
        value for value in audit_paths
        if any(value == str(root) or value.startswith(str(root) + "/")
               for root in forbidden))
    if forbidden_hits:
        failures.append("FORBIDDEN_PROJECT_PATH")

    system_roots = tuple(pathlib.Path(value).resolve() for value in (
        "/lib", "/lib64", "/usr", "/opt/ros/noetic"))
    allowed_roots = (paper,) + system_roots
    outside = []
    for value in dependencies["resolved_paths"]:
        dependency = pathlib.Path(value).resolve(strict=False)
        if not any(_within(dependency, root) for root in allowed_roots):
            outside.append(value)
    outside = _deduplicate(outside)
    if outside:
        failures.append("DEPENDENCY_OUTSIDE_ALLOWED_ROOTS")

    return {
        "complete": not failures,
        "library": str(path),
        "resolved_path": str(resolved),
        "failures": failures,
        "file": file_output.strip(),
        "readelf_header": header_output.strip(),
        "needed": dynamic["needed"],
        "rpath_runpath": dynamic["search_paths"],
        "not_found": dependencies["not_found"],
        "resolved_dependencies": dependencies["resolved_paths"],
        "forbidden_path_hits": forbidden_hits,
        "dependency_paths_outside_allowed_roots": outside,
        "raw_dynamic": dynamic_output.strip(),
        "raw_ldd": ldd_output.strip(),
    }


def audit_required_contract(
        contract_path: pathlib.Path, paper_root: pathlib.Path,
        output_path: pathlib.Path, *,
        forbidden_roots: Iterable[pathlib.Path] = ()) -> Dict[str, Any]:
    contract = json.loads(pathlib.Path(contract_path).read_text(
        encoding="utf-8"))
    reports = []
    failures = []
    plugin_records = contract.get("libraries", contract.get("plugins", []))
    for plugin in plugin_records:
        if plugin.get("runtime_class") != "REQUIRED":
            continue
        resolved_path = plugin.get("resolved_path")
        if not resolved_path:
            report = {
                "complete": False,
                "library": plugin.get("library"),
                "failures": ["REQUIRED_LIBRARY_UNRESOLVED"],
            }
        else:
            try:
                report = audit_shared_library(
                    pathlib.Path(resolved_path), paper_root,
                    forbidden_roots=forbidden_roots)
            except (FileNotFoundError, RuntimeError) as error:
                report = {
                    "complete": False,
                    "library": plugin.get("library"),
                    "resolved_path": str(resolved_path),
                    "failures": ["ELF_AUDIT_COMMAND_FAILED"],
                    "error": str(error),
                }
        reports.append(report)
        failures.extend(
            f"{plugin.get('library')}:{value}"
            for value in report.get("failures", []))
    payload = {
        "schema_version": 1,
        "complete": not failures,
        "contract_path": str(pathlib.Path(contract_path).resolve(strict=True)),
        "required_library_count": len(reports),
        "failures": failures,
        "libraries": reports,
    }
    atomic_write_json(output_path, payload, overwrite=False)
    return payload
