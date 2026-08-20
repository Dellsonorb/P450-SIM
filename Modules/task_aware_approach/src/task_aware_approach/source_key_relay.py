"""Validate the frozen Ground orchestrator's restamped coarse-pose handoff."""

import math

from .model import MeasurementKey, NSEC_PER_SEC


class SourceKeyRelayRejected(ValueError):
    def __init__(self, reason):
        self.reason = reason
        super().__init__(reason)


def _pose(values, name):
    if len(values) != 7:
        raise SourceKeyRelayRejected(name + "_DIMENSION")
    converted = tuple(float(value) for value in values)
    if not all(math.isfinite(value) for value in converted):
        raise SourceKeyRelayRejected(name + "_NONFINITE")
    return converted


def _stamp_ns(key):
    return key.secs * NSEC_PER_SEC + key.nsecs


def validate_restamped_pair(source_key, source_frame, source_pose,
                            request_key, request_frame, request_pose,
                            trusted_frame, max_ros_delay, pose_tolerance):
    """Return the original key only for an unchanged, bounded Ground request."""
    if not isinstance(source_key, MeasurementKey) or not isinstance(
            request_key, MeasurementKey):
        raise SourceKeyRelayRejected("INVALID_KEY")
    trusted = str(trusted_frame).lstrip("/")
    source_frame = str(source_frame).lstrip("/")
    request_frame = str(request_frame).lstrip("/")
    if not trusted or source_frame != trusted or request_frame != trusted:
        raise SourceKeyRelayRejected("UNTRUSTED_FRAME")
    if _stamp_ns(source_key) == 0:
        raise SourceKeyRelayRejected("ZERO_SOURCE_STAMP")
    if request_key.seq != source_key.seq:
        raise SourceKeyRelayRejected("SOURCE_SEQ_MISMATCH")

    max_delay = float(max_ros_delay)
    tolerance = float(pose_tolerance)
    if (not math.isfinite(max_delay) or max_delay <= 0.0 or
            not math.isfinite(tolerance) or tolerance < 0.0):
        raise SourceKeyRelayRejected("INVALID_LIMIT")
    delay_ns = _stamp_ns(request_key) - _stamp_ns(source_key)
    if delay_ns < 0:
        raise SourceKeyRelayRejected("REQUEST_PREDATES_SOURCE")
    if delay_ns > int(max_delay * NSEC_PER_SEC):
        raise SourceKeyRelayRejected("REQUEST_DELAY_EXCEEDED")

    source_values = _pose(source_pose, "SOURCE_POSE")
    request_values = _pose(request_pose, "REQUEST_POSE")
    if any(abs(left - right) > tolerance
           for left, right in zip(source_values, request_values)):
        raise SourceKeyRelayRejected("POSE_MUTATED")
    return source_key
