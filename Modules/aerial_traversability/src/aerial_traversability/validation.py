"""Fail-closed validation helpers shared by M5 ROS wrappers."""

import math
from typing import Optional

import numpy as np


def normalize_frame(frame: str) -> str:
    return str(frame).strip().lstrip("/")


def finite_json_value(value):
    value = float(value)
    return value if math.isfinite(value) else None


def validate_frame(frame: str, expected: Optional[str] = None) -> str:
    normalized = normalize_frame(frame)
    if not normalized:
        return "EMPTY_FRAME"
    if expected and normalized != normalize_frame(expected):
        return "UNEXPECTED_FRAME"
    return "VALID"


def validate_stamp(
    now: float,
    stamp: float,
    max_age: float,
    future_tolerance: float,
) -> str:
    values = (now, stamp, max_age, future_tolerance)
    if not all(math.isfinite(float(value)) for value in values):
        return "INVALID_TIME"
    if now <= 0.0:
        return "CLOCK_NOT_READY"
    if stamp <= 0.0:
        return "ZERO_STAMP"
    if max_age <= 0.0 or future_tolerance < 0.0:
        return "INVALID_TIME_POLICY"
    if stamp - now > future_tolerance:
        return "FUTURE"
    if now - stamp > max_age:
        return "STALE"
    return "VALID"


def finite_nonzero_points(points: np.ndarray, minimum_range: float) -> np.ndarray:
    if not math.isfinite(float(minimum_range)) or minimum_range <= 0.0:
        raise ValueError("minimum_range must be finite and positive")
    array = np.asarray(points, dtype=np.float64)
    if array.ndim != 2 or array.shape[1:] != (3,):
        raise ValueError("points must have shape (N, 3)")
    finite = np.all(np.isfinite(array), axis=1)
    squared_range = np.full(array.shape[0], -1.0, dtype=np.float64)
    squared_range[finite] = np.sum(np.square(array[finite]), axis=1)
    keep = finite & (squared_range >= float(minimum_range) ** 2)
    return np.array(array[keep], dtype=np.float64, copy=True)


def validate_rigid_transform(translation, quaternion, norm_tolerance=1e-3) -> str:
    translation = np.asarray(translation, dtype=np.float64)
    quaternion = np.asarray(quaternion, dtype=np.float64)
    if translation.shape != (3,) or quaternion.shape != (4,):
        return "INVALID_TRANSFORM_SHAPE"
    if not np.all(np.isfinite(translation)) or not np.all(np.isfinite(quaternion)):
        return "NONFINITE_TRANSFORM"
    norm = float(np.linalg.norm(quaternion))
    if norm <= 1e-12 or abs(norm - 1.0) > float(norm_tolerance):
        return "INVALID_QUATERNION"
    return "VALID"


def compose_rigid_transforms(
    parent_translation,
    parent_quaternion,
    child_translation,
    child_quaternion,
):
    """Compose parent<-link and link<-sensor rigid transforms."""
    for translation, quaternion in (
        (parent_translation, parent_quaternion),
        (child_translation, child_quaternion),
    ):
        state = validate_rigid_transform(translation, quaternion)
        if state != "VALID":
            raise ValueError(state)

    translated_child = rigid_transform_points(
        np.asarray([child_translation], dtype=np.float64),
        parent_translation,
        parent_quaternion,
    )[0]
    ax, ay, az, aw = np.asarray(parent_quaternion, dtype=np.float64)
    bx, by, bz, bw = np.asarray(child_quaternion, dtype=np.float64)
    quaternion = np.asarray(
        [
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        ],
        dtype=np.float64,
    )
    quaternion /= np.linalg.norm(quaternion)
    return tuple(translated_child.tolist()), tuple(quaternion.tolist())


def extrinsic_error(
    actual_translation,
    actual_quaternion,
    expected_translation,
    expected_quaternion,
):
    """Return translation and shortest quaternion-angle errors."""
    for translation, quaternion in (
        (actual_translation, actual_quaternion),
        (expected_translation, expected_quaternion),
    ):
        state = validate_rigid_transform(translation, quaternion)
        if state != "VALID":
            raise ValueError(state)
    actual_translation = np.asarray(actual_translation, dtype=np.float64)
    expected_translation = np.asarray(expected_translation, dtype=np.float64)
    actual_quaternion = np.asarray(actual_quaternion, dtype=np.float64)
    expected_quaternion = np.asarray(expected_quaternion, dtype=np.float64)
    actual_quaternion /= np.linalg.norm(actual_quaternion)
    expected_quaternion /= np.linalg.norm(expected_quaternion)
    translation_error = float(
        np.linalg.norm(actual_translation - expected_translation)
    )
    quaternion_dot = float(abs(np.dot(actual_quaternion, expected_quaternion)))
    angle_error = 2.0 * math.acos(min(1.0, max(0.0, quaternion_dot)))
    return translation_error, angle_error


def rigid_transform_points(points, translation, quaternion) -> np.ndarray:
    state = validate_rigid_transform(translation, quaternion)
    if state != "VALID":
        raise ValueError(state)
    points = np.asarray(points, dtype=np.float64)
    if points.ndim != 2 or points.shape[1:] != (3,):
        raise ValueError("points must have shape (N, 3)")
    x, y, z, w = np.asarray(quaternion, dtype=np.float64)
    rotation = np.asarray(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),
             2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z),
             2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w),
             1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )
    return points.dot(rotation.T) + np.asarray(translation, dtype=np.float64)
