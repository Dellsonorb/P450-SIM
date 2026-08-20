"""Validation helpers for exact-measurement RGB/mask evidence."""

import hashlib
import pathlib


REQUIRED_IMAGES = (
    "raw_rgb.png",
    "mask.png",
    "debug_rgb.png",
    "composite.png",
)


def sha256_file(path):
    return hashlib.sha256(pathlib.Path(path).read_bytes()).hexdigest()


def validate_visual_manifest(manifest, directory, require_distractor):
    directory = pathlib.Path(directory)
    entries = manifest.get("entries") if isinstance(manifest, dict) else None
    entries_valid = isinstance(entries, list) and bool(entries)
    exact = entries_valid
    hashes = entries_valid
    selected = entries_valid
    distractor = not require_distractor
    robot_excluded = not require_distractor
    if entries_valid:
        for entry in entries:
            if not isinstance(entry, dict):
                exact = hashes = selected = False
                continue
            exact = exact and (
                isinstance(entry.get("measurement_stamp_ns"), int) and
                entry.get("measurement_stamp_ns") > 0 and
                entry.get("measurement_stamp_ns") ==
                entry.get("image_stamp_ns"))
            selected = selected and (
                entry.get("accepted_candidate_count") == 1 and
                int(entry.get("selected_mask_pixels", 0)) > 0)
            files = entry.get("files")
            if not isinstance(files, dict):
                hashes = False
            else:
                for name in REQUIRED_IMAGES:
                    path = directory / name if len(entries) == 1 else directory / str(entry.get("viewpoint")) / name
                    expected = files.get(name)
                    hashes = hashes and path.is_file() and isinstance(expected, str)
                    if path.is_file() and isinstance(expected, str):
                        hashes = hashes and sha256_file(path) == expected
            if (int(entry.get("proposal_count", 0)) >= 2 and
                    int(entry.get("rejected_candidate_count", 0)) >= 1 and
                    entry.get("accepted_candidate_count") == 1):
                distractor = True
            references = entry.get("robot_references")
            if not isinstance(references, list):
                references = []
            for reference in references:
                if (isinstance(reference, dict) and
                        reference.get("visible") is True and
                        reference.get("selected_mask_pixels") == 0):
                    robot_excluded = True
                    distractor = True
    return {
        "visual_entries_present": entries_valid,
        "exact_measurement_pair": bool(exact),
        "artifact_hashes_valid": bool(hashes),
        "single_brick_component_selected": bool(selected),
        "robot_structure_excluded": bool(robot_excluded),
        "distractor_rejected": bool(distractor),
    }
