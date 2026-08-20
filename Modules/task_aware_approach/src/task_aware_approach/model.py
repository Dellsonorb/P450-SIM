"""Immutable inputs and deterministic approach candidate generation."""

from dataclasses import dataclass
import math


NSEC_PER_SEC = 1_000_000_000


def _is_integer(value):
    return isinstance(value, int) and not isinstance(value, bool)


def _finite_tuple(values, length, name):
    if len(values) != length:
        raise ValueError("{} requires {} values".format(name, length))
    converted = tuple(float(value) for value in values)
    if not all(math.isfinite(value) for value in converted):
        raise ValueError("{} values must be finite".format(name))
    return converted


def normalize_angle(angle):
    value = float(angle)
    if not math.isfinite(value):
        raise ValueError("angle must be finite")
    return (value + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class MeasurementKey:
    secs: int
    nsecs: int
    seq: int

    def __post_init__(self):
        values = (self.secs, self.nsecs, self.seq)
        if not all(_is_integer(value) for value in values):
            raise ValueError("measurement key values must be integers")
        if self.secs < 0 or not 0 <= self.nsecs < NSEC_PER_SEC or self.seq < 0:
            raise ValueError("measurement key is out of range")


@dataclass(frozen=True)
class ApproachCandidate:
    identifier: str
    x: float
    y: float
    yaw: float
    work_distance: float
    heading_source: str
    priority: int
    source_key: MeasurementKey


def _candidate(identifier, heading_source, priority, heading, brick,
               work_distance, arm_offset, source_key):
    heading = normalize_angle(heading)
    forward = arm_offset[0] + work_distance
    lateral = arm_offset[1]
    cosine = math.cos(heading)
    sine = math.sin(heading)
    return ApproachCandidate(
        identifier=identifier,
        x=brick[0] - cosine * forward + sine * lateral,
        y=brick[1] - sine * forward - cosine * lateral,
        yaw=heading,
        work_distance=work_distance,
        heading_source=heading_source,
        priority=priority,
        source_key=source_key,
    )


def generate_candidates(brick_pose, current_pose, source_key, work_distance,
                        arm_offset, radial_count=8,
                        duplicate_tolerance=1e-6):
    """Generate a Brick-relative radial lattice plus a unique direct bearing."""
    brick = _finite_tuple(brick_pose, 3, "brick_pose")
    current = _finite_tuple(current_pose, 3, "current_pose")
    offset = _finite_tuple(arm_offset, 2, "arm_offset")
    if not isinstance(source_key, MeasurementKey):
        raise ValueError("source_key must be a MeasurementKey")
    if not _is_integer(radial_count) or radial_count < 4 or radial_count % 4:
        raise ValueError("radial_count must be a positive multiple of four")
    work_distance = float(work_distance)
    duplicate_tolerance = float(duplicate_tolerance)
    if (not math.isfinite(work_distance) or work_distance <= 0.0 or
            not math.isfinite(duplicate_tolerance) or duplicate_tolerance < 0.0 or
            offset[0] + work_distance <= 0.0):
        raise ValueError("candidate distances and tolerance are invalid")

    headings = []
    for index in range(radial_count):
        degrees = int(round(index * 360.0 / radial_count)) % 360
        headings.append((
            "radial_{:03d}".format(degrees),
            "brick_radial",
            brick[2] + index * 2.0 * math.pi / radial_count,
        ))
    dx = brick[0] - current[0]
    dy = brick[1] - current[1]
    direct = current[2] if math.hypot(dx, dy) <= 1e-9 else math.atan2(dy, dx)
    headings.append(("direct", "direct", direct))

    candidates = []
    accepted = []
    for identifier, heading_source, heading in headings:
        heading = normalize_angle(heading)
        if any(abs(normalize_angle(heading - prior)) <= duplicate_tolerance
               for prior in accepted):
            continue
        candidate = _candidate(
            identifier, heading_source, len(candidates), heading, brick,
            work_distance, offset, source_key,
        )
        candidates.append(candidate)
        accepted.append(heading)
    return tuple(candidates)
