"""Fail-closed provenance and artifact binding for one M3 trial."""

import hashlib
import json
import pathlib


class EvidenceError(ValueError):
    pass


REQUIRED_ARTIFACTS = (
    "result.json",
    "provenance.json",
    "overlay-manifest.json",
    "scenario.yaml",
    "aerial-scenario.yaml",
    "viewpoint.yaml",
    "world.sdf",
    "traversal-obstacle.sdf",
    "runtime.log",
)


def _load(path):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise EvidenceError("cannot read {}: {}".format(path.name, error))


def _sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def build_trial_manifest(run_directory, expected, launch_exit_code):
    root = pathlib.Path(run_directory)
    missing = [name for name in REQUIRED_ARTIFACTS
               if not (root / name).is_file()]
    if missing:
        raise EvidenceError("required artifact missing: {}".format(
            ",".join(missing)))
    result = _load(root / "result.json")
    provenance = _load(root / "provenance.json")
    overlay = _load(root / "overlay-manifest.json")
    for key, value in expected.items():
        if provenance.get(key) != value:
            raise EvidenceError("{} provenance mismatch".format(key))
    for key in ("strategy", "scenario_id", "scenario_hash"):
        if result.get(key) != expected[key]:
            raise EvidenceError("{} result mismatch".format(key))
    if not result.get("infrastructure_complete"):
        raise EvidenceError("trial infrastructure did not complete")
    if not result.get("terminal_recorded"):
        raise EvidenceError("trial terminal outcome was not recorded")
    if result.get("coarse_publish_count") not in (0, 1):
        raise EvidenceError("coarse publication count is invalid")
    if (not provenance.get("m3_clean_at_launch") or
            not provenance.get("ground_clean_at_launch")):
        raise EvidenceError("sources were not clean at launch")
    for key in ("ros_distro", "ubuntu_release", "gazebo_version",
                "moveit_version", "px4_git_head", "launch_command"):
        if not provenance.get(key):
            raise EvidenceError("{} provenance is missing".format(key))
    if (overlay.get("state") != "BUILT" or not overlay.get("ground_clean") or
            overlay.get("ground_commit") != expected["ground_commit"] or
            overlay.get("ground_source_sha256") !=
            expected["ground_source_sha256"]):
        raise EvidenceError("Ground overlay provenance mismatch")
    if int(launch_exit_code) != 0:
        raise EvidenceError("trial launch exited nonzero")
    artifacts = {
        name: _sha256(root / name) for name in REQUIRED_ARTIFACTS
    }
    return {
        "evidence_complete": True,
        "launch_exit_code": int(launch_exit_code),
        "strategy": expected["strategy"],
        "scenario_id": expected["scenario_id"],
        "scenario_hash": expected["scenario_hash"],
        "m3_git_head": expected["m3_git_head"],
        "m3_package_tree": expected["m3_package_tree"],
        "ground_commit": expected["ground_commit"],
        "ground_source_sha256": expected["ground_source_sha256"],
        "downstream_source_hash": expected["downstream_source_hash"],
        "artifacts": artifacts,
    }


def _build_matrix_manifest(run_directory, ordered_pairs, source,
                           completion_count, scenario_count,
                           matrix_filename):
    root = pathlib.Path(run_directory)
    if len(ordered_pairs) != completion_count:
        raise EvidenceError(
            "matrix requires exactly {} ordered pairs".format(
                completion_count))
    records = []
    downstream = set()
    for ordinal, (scenario_id, strategy, relative_directory) in enumerate(
            ordered_pairs, 1):
        trial_root = root / relative_directory
        manifest = _load(trial_root / "manifest.json")
        provenance = _load(trial_root / "provenance.json")
        result = _load(trial_root / "result.json")
        if (not manifest.get("evidence_complete") or
                manifest.get("scenario_id") != scenario_id or
                manifest.get("strategy") != strategy or
                result.get("scenario_id") != scenario_id or
                result.get("strategy") != strategy):
            raise EvidenceError("trial {} identity/evidence mismatch".format(
                ordinal))
        for key in ("m3_git_head", "m3_package_tree", "ground_commit",
                    "ground_source_sha256"):
            if provenance.get(key) != source.get(key):
                raise EvidenceError("trial {} {} mismatch".format(
                    ordinal, key))
        downstream.add(result.get("downstream_source_hash"))
        records.append({
            "ordinal": ordinal,
            "scenario_id": scenario_id,
            "strategy": strategy,
            "directory": relative_directory,
            "manifest_sha256": _sha256(trial_root / "manifest.json"),
            "result_sha256": _sha256(trial_root / "result.json"),
        })
    if len(downstream) != 1 or None in downstream:
        raise EvidenceError("matrix downstream source mismatch")
    names = (matrix_filename, "trials.json", "summary.json",
             "comparison.csv", "REPORT.md", "matrix.log")
    missing = [name for name in names if not (root / name).is_file()]
    if missing:
        raise EvidenceError("matrix artifact missing: {}".format(
            ",".join(missing)))
    return {
        "evidence_complete": True,
        "completion_count": completion_count,
        "scenario_count": scenario_count,
        "m3_git_head": source["m3_git_head"],
        "m3_package_tree": source["m3_package_tree"],
        "ground_commit": source["ground_commit"],
        "ground_source_sha256": source["ground_source_sha256"],
        "downstream_source_hash": next(iter(downstream)),
        "artifacts": {name: _sha256(root / name) for name in names},
        "trials": records,
    }


def build_matrix_manifest(run_directory, ordered_pairs, source):
    """Bind one exact Pilot 15x2 run to its per-trial evidence."""
    return _build_matrix_manifest(
        run_directory, ordered_pairs, source, 30, 15,
        "benchmark_matrix.yaml")


def build_paper_matrix_manifest(run_directory, ordered_pairs, source):
    """Bind one exact M3.1 18x2 run to its per-trial evidence."""
    return _build_matrix_manifest(
        run_directory, ordered_pairs, source, 36, 18,
        "paper_benchmark_matrix.yaml")
