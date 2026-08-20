"""Independent dense approach sampling and fail-closed result summaries."""

from dataclasses import dataclass
import math

from .model import ApproachCandidate, MeasurementKey, normalize_angle


@dataclass(frozen=True)
class DenseSweepSpec:
    bearing_step_deg: float
    center_distances: tuple
    yaw_offsets_deg: tuple

    def validate(self):
        step = float(self.bearing_step_deg)
        if not math.isfinite(step) or step <= 0.0:
            raise ValueError("bearing step must be finite and positive")
        count = 360.0 / step
        if abs(count - round(count)) > 1e-9:
            raise ValueError("bearing step must divide 360 degrees")
        if not self.center_distances or not self.yaw_offsets_deg:
            raise ValueError("dense sweep axes must be non-empty")
        distances = tuple(float(value) for value in self.center_distances)
        offsets = tuple(float(value) for value in self.yaw_offsets_deg)
        if (not all(math.isfinite(value) and value > 0.0
                    for value in distances) or
                not all(math.isfinite(value) for value in offsets)):
            raise ValueError("dense sweep samples must be finite")
        if len(set(distances)) != len(distances) or \
                len(set(offsets)) != len(offsets):
            raise ValueError("dense sweep samples must be unique")
        return int(round(count)), distances, offsets


def _identifier(bearing_deg, center_distance, yaw_offset_deg):
    return "dense_b{:03d}_d{:04d}_o{:+04d}".format(
        int(round(bearing_deg)) % 360,
        int(round(center_distance * 1000.0)),
        int(round(yaw_offset_deg)))


def generate_dense_candidates(brick_pose, source_key, spec):
    if not isinstance(source_key, MeasurementKey):
        raise ValueError("source_key must be a MeasurementKey")
    if len(brick_pose) != 3 or not all(math.isfinite(float(value))
                                       for value in brick_pose):
        raise ValueError("brick pose must contain three finite values")
    count, distances, offsets = spec.validate()
    brick_x, brick_y = float(brick_pose[0]), float(brick_pose[1])
    candidates = []
    for bearing_index in range(count):
        bearing_deg = bearing_index * float(spec.bearing_step_deg)
        bearing = math.radians(bearing_deg)
        for distance in distances:
            x = brick_x - distance * math.cos(bearing)
            y = brick_y - distance * math.sin(bearing)
            for offset_deg in offsets:
                candidates.append(ApproachCandidate(
                    identifier=_identifier(
                        bearing_deg, distance, offset_deg),
                    x=x, y=y,
                    yaw=normalize_angle(
                        bearing + math.radians(offset_deg)),
                    work_distance=distance,
                    heading_source="dense_independent",
                    priority=len(candidates),
                    source_key=source_key,
                ))
    if len({item.identifier for item in candidates}) != len(candidates):
        raise ValueError("dense sweep identifiers are not unique")
    return tuple(candidates)


_GATES = (
    ("footprint_clear", "FOOTPRINT_COLLISION"),
    ("plan_available", "NO_GLOBAL_PLAN"),
    ("path_clear", "PATH_COLLISION"),
    ("target_clear", "TARGET_SWEEP_COLLISION"),
    ("manipulation_reachable", "MANIPULATION_UNREACHABLE"),
    ("refine_observable", "REFINE_UNOBSERVABLE"),
)


def summarize_dense_sweep(rows):
    rows = tuple(rows)
    rejection_counts = {reason: 0 for _field, reason in _GATES}
    rejection_counts["HEADING_UNSUPPORTED"] = 0
    six_gate_feasible = []
    runtime_feasible = []
    for row in rows:
        physical_ok = True
        for field, reason in _GATES:
            if row.get(field) is not True:
                rejection_counts[reason] += 1
                physical_ok = False
        if physical_ok:
            six_gate_feasible.append(str(row.get("id", "")))
        if row.get("heading_supported") is not True:
            rejection_counts["HEADING_UNSUPPORTED"] += 1
        elif physical_ok:
            runtime_feasible.append(str(row.get("id", "")))
    return {
        "candidate_count": len(rows),
        "six_gate_feasible_count": len(six_gate_feasible),
        "six_gate_feasible_ids": six_gate_feasible,
        "runtime_feasible_count": len(runtime_feasible),
        "runtime_feasible_ids": runtime_feasible,
        "rejection_counts": rejection_counts,
    }
