"""Pure validation and planar transform logic for the aerial-ground bridge."""

from dataclasses import dataclass
import json
import math


NSEC_PER_SEC = 1000000000


class BridgeRejected(ValueError):
    """A stable, externally reportable fail-closed rejection."""

    def __init__(self, reason, detail=""):
        super().__init__(detail or reason)
        self.reason = reason
        self.detail = detail or reason


@dataclass(frozen=True)
class MeasurementKey:
    secs: int
    nsecs: int
    seq: int


@dataclass(frozen=True)
class QualityRecord:
    key: MeasurementKey
    viewpoint: str
    position: tuple
    yaw: float
    payload: dict


@dataclass(frozen=True)
class ValidatedPose:
    key: MeasurementKey
    frame_id: str
    position: tuple
    yaw: float
    quaternion: tuple


def _strict_integer(value, name):
    if isinstance(value, bool) or not isinstance(value, int):
        raise BridgeRejected("INVALID_QUALITY", "{} must be an integer".format(name))
    return value


def _finite_tuple(values, length, reason):
    if len(values) != length:
        raise BridgeRejected(reason, "expected {} values".format(length))
    converted = tuple(float(value) for value in values)
    if not all(math.isfinite(value) for value in converted):
        raise BridgeRejected(reason, "values must be finite")
    return converted


def measurement_key(secs, nsecs, seq):
    for value, name in ((secs, "secs"), (nsecs, "nsecs"), (seq, "seq")):
        if isinstance(value, bool) or not isinstance(value, int):
            raise BridgeRejected("INVALID_IDENTITY", "{} must be an integer".format(name))
    if secs < 0 or not 0 <= nsecs < NSEC_PER_SEC or seq < 0:
        raise BridgeRejected("INVALID_IDENTITY", "timestamp/sequence out of range")
    return MeasurementKey(secs, nsecs, seq)


def _normalize_quaternion(quaternion, reason):
    values = _finite_tuple(quaternion, 4, reason)
    norm = math.sqrt(sum(value * value for value in values))
    if norm < 1e-9:
        raise BridgeRejected(reason, "quaternion norm is zero")
    return tuple(value / norm for value in values)


def _quaternion_rpy(quaternion):
    x, y, z, w = quaternion
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def _normalize_angle(angle):
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def parse_quality(raw_json):
    try:
        payload = json.loads(raw_json)
        if not isinstance(payload, dict):
            raise ValueError("quality payload is not an object")
    except (TypeError, ValueError) as error:
        raise BridgeRejected("INVALID_QUALITY", str(error))
    if payload.get("state") != "VALID":
        raise BridgeRejected("QUALITY_NOT_VALID")
    try:
        secs = _strict_integer(payload["measurement_stamp_secs"], "measurement_stamp_secs")
        nsecs = _strict_integer(payload["measurement_stamp_nsecs"], "measurement_stamp_nsecs")
        seq = _strict_integer(payload["source_seq"], "source_seq")
        key = measurement_key(secs, nsecs, seq)
        viewpoint = payload["viewpoint"]
        if not isinstance(viewpoint, str) or not viewpoint:
            raise ValueError("viewpoint must be a non-empty string")
        position = _finite_tuple((payload["x"], payload["y"], payload["z"]), 3,
                                 "INVALID_QUALITY")
        yaw = float(payload["yaw"])
        if not math.isfinite(yaw):
            raise ValueError("yaw must be finite")
    except BridgeRejected as error:
        if error.reason == "INVALID_IDENTITY":
            raise BridgeRejected("INVALID_QUALITY", error.detail)
        raise
    except (KeyError, TypeError, ValueError) as error:
        raise BridgeRejected("INVALID_QUALITY", str(error))
    return QualityRecord(key, viewpoint, position, _normalize_angle(yaw), payload)


def validate_pose(frame_id, secs, nsecs, seq, position, quaternion,
                  now_secs, now_nsecs, trusted_frame, max_pose_age,
                  future_tolerance, planar_tolerance):
    if frame_id != trusted_frame:
        raise BridgeRejected("UNTRUSTED_FRAME")
    try:
        key = measurement_key(secs, nsecs, seq)
    except BridgeRejected as error:
        raise BridgeRejected("ZERO_STAMP" if secs == 0 and nsecs == 0 else error.reason,
                             error.detail)
    if key.secs == 0 and key.nsecs == 0:
        raise BridgeRejected("ZERO_STAMP")
    now_ns = int(now_secs) * NSEC_PER_SEC + int(now_nsecs)
    stamp_ns = key.secs * NSEC_PER_SEC + key.nsecs
    age_ns = now_ns - stamp_ns
    if age_ns > int(float(max_pose_age) * NSEC_PER_SEC):
        raise BridgeRejected("STALE")
    if age_ns < -int(float(future_tolerance) * NSEC_PER_SEC):
        raise BridgeRejected("FUTURE")
    validated_position = _finite_tuple(position, 3, "INVALID_POSITION")
    normalized = _normalize_quaternion(quaternion, "INVALID_QUATERNION")
    roll, pitch, yaw = _quaternion_rpy(normalized)
    if abs(roll) > planar_tolerance or abs(pitch) > planar_tolerance:
        raise BridgeRejected("NON_PLANAR_POSE")
    yaw = _normalize_angle(yaw)
    yaw_quaternion = (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
    return ValidatedPose(key, frame_id, validated_position, yaw, yaw_quaternion)


def quality_matches_pose(quality, pose, position_tolerance, yaw_tolerance):
    if quality.key != pose.key:
        raise BridgeRejected("QUALITY_MISMATCH", "measurement identity differs")
    distance = math.sqrt(sum(
        (quality.position[index] - pose.position[index]) ** 2 for index in range(3)
    ))
    yaw_error = abs(_normalize_angle(quality.yaw - pose.yaw))
    if distance > position_tolerance or yaw_error > yaw_tolerance:
        raise BridgeRejected("QUALITY_MISMATCH", "quality values differ from pose")
    return True


def validate_planar_transform(translation, quaternion, planar_tolerance):
    _finite_tuple(translation, 3, "INVALID_TF")
    normalized = _normalize_quaternion(quaternion, "INVALID_TF")
    roll, pitch, yaw = _quaternion_rpy(normalized)
    if abs(roll) > planar_tolerance or abs(pitch) > planar_tolerance:
        raise BridgeRejected("NON_PLANAR_TF")
    return _normalize_angle(yaw)


def apply_planar_transform(pose, translation, transform_yaw, target_frame):
    tx, ty, tz = _finite_tuple(translation, 3, "INVALID_TF")
    cosine = math.cos(transform_yaw)
    sine = math.sin(transform_yaw)
    x, y, z = pose.position
    output_position = (
        tx + cosine * x - sine * y,
        ty + sine * x + cosine * y,
        tz + z,
    )
    yaw = _normalize_angle(pose.yaw + transform_yaw)
    quaternion = (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
    return ValidatedPose(pose.key, target_frame, output_position, yaw, quaternion)


class DuplicateTracker:
    def __init__(self):
        self._published = set()

    def ensure_new(self, key):
        if key in self._published:
            raise BridgeRejected("DUPLICATE")

    def mark_published(self, key):
        self._published.add(key)
