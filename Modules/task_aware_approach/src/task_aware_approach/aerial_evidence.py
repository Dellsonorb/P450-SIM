"""Independent, conservative M5 aerial evidence evaluation.

This module deliberately has no ROS imports.  ROS wrappers convert messages
to :class:`AerialGridMessage`, pair them by integer nanosecond stamp, and pass
only validated immutable snapshots to the evaluator.
"""

from dataclasses import dataclass
import math
from typing import Optional, Sequence, Tuple

from .feasibility import interpolate_plan_path
from .model import normalize_angle


NSEC_PER_SEC = 1_000_000_000
VALID_VALUES = frozenset((-1, 0, 100))


class AerialSnapshotError(ValueError):
    """Stable fail-closed error surfaced in M4 mission status."""

    def __init__(self, reason, detail=""):
        self.reason = str(reason)
        self.detail = str(detail)
        message = self.reason if not self.detail else "{}: {}".format(
            self.reason, self.detail)
        super().__init__(message)


def _finite(value, reason, name):
    try:
        converted = float(value)
    except (TypeError, ValueError):
        raise AerialSnapshotError(reason, "{} is not numeric".format(name))
    if not math.isfinite(converted):
        raise AerialSnapshotError(reason, "{} is not finite".format(name))
    return converted


def _integer(value, reason, name):
    if isinstance(value, bool):
        raise AerialSnapshotError(reason, "{} is not an integer".format(name))
    try:
        converted = int(value)
    except (TypeError, ValueError, OverflowError):
        raise AerialSnapshotError(reason, "{} is not an integer".format(name))
    if converted != value:
        raise AerialSnapshotError(reason, "{} is not an integer".format(name))
    return converted


def _frame(value):
    return str(value).strip().lstrip("/")


def _status_stamp_ns(value):
    seconds = _finite(value, "AERIAL_STATUS_INVALID", "source_stamp")
    if seconds <= 0.0:
        raise AerialSnapshotError(
            "AERIAL_STATUS_INVALID", "source_stamp is not positive")
    return int(round(seconds * NSEC_PER_SEC))


def _validate_age(stamp_ns, now_ns, max_age_ns, future_tolerance_ns,
                  stale_reason, future_reason, name):
    stamp_ns = _integer(stamp_ns, "AERIAL_MAP_INVALID", name)
    now_ns = _integer(now_ns, "AERIAL_MAP_INVALID", "now_ns")
    max_age_ns = _integer(max_age_ns, "AERIAL_MAP_INVALID", "max_age_ns")
    future_tolerance_ns = _integer(
        future_tolerance_ns, "AERIAL_MAP_INVALID", "future_tolerance_ns")
    if stamp_ns <= 0 or now_ns <= 0 or max_age_ns <= 0 or future_tolerance_ns < 0:
        raise AerialSnapshotError("AERIAL_MAP_INVALID", "invalid time policy")
    age = now_ns - stamp_ns
    if age > max_age_ns:
        raise AerialSnapshotError(stale_reason, "{} age_ns={}".format(name, age))
    if age < -future_tolerance_ns:
        raise AerialSnapshotError(future_reason, "{} age_ns={}".format(name, age))


def _planar_origin_yaw(quaternion, tolerance):
    if len(quaternion) != 4:
        raise AerialSnapshotError(
            "AERIAL_MAP_ORIGIN_INVALID", "quaternion requires four values")
    values = tuple(_finite(
        value, "AERIAL_MAP_ORIGIN_INVALID", "origin quaternion")
        for value in quaternion)
    norm = math.sqrt(sum(value * value for value in values))
    if norm <= 1e-12 or abs(norm - 1.0) > 1e-3:
        raise AerialSnapshotError(
            "AERIAL_MAP_ORIGIN_INVALID", "quaternion is not unit length")
    x, y, z, w = (value / norm for value in values)
    roll = math.atan2(2.0 * (w * x + y * z),
                      1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y),
                     1.0 - 2.0 * (y * y + z * z))
    if max(abs(roll), abs(pitch), abs(normalize_angle(yaw))) > tolerance:
        raise AerialSnapshotError(
            "AERIAL_MAP_ORIGIN_INVALID", "rotated map origins are unsupported")


@dataclass(frozen=True)
class AerialGridMessage:
    """ROS-free fields copied from one OccupancyGrid message."""

    stamp_ns: int
    frame_id: str
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    origin_z: float
    origin_quaternion: Tuple[float, float, float, float]
    data: Tuple[int, ...]


@dataclass(frozen=True)
class AerialGridSnapshot:
    stamp_ns: int
    frame_id: str
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    data: Tuple[int, ...]
    task_center_xy: Tuple[float, float]
    task_center_error: float
    map_received_ns: int
    status_received_ns: int
    status_reason: str
    status_stamp_ns: int
    pair_key_exact: bool


@dataclass(frozen=True)
class PlanarTransform:
    """Planar ``aerial_frame <- target_frame`` transform."""

    x: float
    y: float
    yaw: float

    def __post_init__(self):
        values = tuple(float(value) for value in (self.x, self.y, self.yaw))
        if not all(math.isfinite(value) for value in values):
            raise ValueError("planar transform must be finite")
        object.__setattr__(self, "x", values[0])
        object.__setattr__(self, "y", values[1])
        object.__setattr__(self, "yaw", normalize_angle(values[2]))


@dataclass(frozen=True)
class AerialEvidence:
    state: str
    reason: str
    hard_reject: bool
    occupied_cell_count: int
    free_cell_count: int
    unknown_cell_count: int
    outside_cell_count: int
    occupied_ratio: float
    free_ratio: float
    unknown_ratio: float
    path_pose_count: int
    unique_cell_count: int
    target_excluded_cell_count: int
    self_excluded_cell_count: int
    map_stamp_ns: int
    map_frame: str
    task_center_error: float
    transform_stamp_ns: int
    aerial_adjustment: Optional[float]
    status_stamp_ns: int = 0
    pair_key_exact: bool = False


class ExactAerialPairCache:
    """Bounded map/status cache that never pairs by arrival order."""

    def __init__(self, capacity):
        if isinstance(capacity, bool) or int(capacity) != capacity or capacity <= 0:
            raise ValueError("pair cache capacity must be a positive integer")
        self.capacity = int(capacity)
        self._maps = {}
        self._statuses = {}

    @staticmethod
    def _key(value):
        if isinstance(value, bool) or int(value) != value or value <= 0:
            raise ValueError("pair cache key must be a positive integer")
        return int(value)

    @staticmethod
    def _received(value):
        if isinstance(value, bool) or int(value) != value or value <= 0:
            raise ValueError("pair cache receipt must be a positive integer")
        return int(value)

    def _prune(self, cache):
        while len(cache) > self.capacity:
            cache.pop(min(cache))

    def put_map(self, key, value, received_ns):
        self._maps[self._key(key)] = (value, self._received(received_ns))
        self._prune(self._maps)

    def put_status(self, key, value, received_ns):
        self._statuses[self._key(key)] = (value, self._received(received_ns))
        self._prune(self._statuses)

    def newest_pair(self):
        matched = set(self._maps).intersection(self._statuses)
        if not matched:
            return None
        key = max(matched)
        map_value, map_received = self._maps[key]
        status_value, status_received = self._statuses[key]
        return key, map_value, map_received, status_value, status_received

    @property
    def map_count(self):
        return len(self._maps)

    @property
    def status_count(self):
        return len(self._statuses)


def validate_snapshot(grid, status_payload, now_ns, map_received_ns,
                      status_received_ns, expected_frame, max_age_ns,
                      future_tolerance_ns, expected_task_center_xy,
                      task_center_tolerance, map_center_tolerance=1e-6,
                      planarity_tolerance=1e-6):
    """Validate one exact-paired map/status snapshot at its use time."""
    if not isinstance(grid, AerialGridMessage) or not isinstance(status_payload, dict):
        raise AerialSnapshotError("AERIAL_MAP_INVALID", "invalid snapshot types")
    expected_frame = _frame(expected_frame)
    if not expected_frame:
        raise AerialSnapshotError("AERIAL_FRAME_INVALID", "empty expected frame")
    if _frame(grid.frame_id) != expected_frame:
        raise AerialSnapshotError("AERIAL_FRAME_INVALID", "map frame mismatch")
    if status_payload.get("state") != "VALID":
        raise AerialSnapshotError("AERIAL_STATUS_INVALID", "status is not VALID")
    if _frame(status_payload.get("world_frame", "")) != expected_frame:
        raise AerialSnapshotError("AERIAL_FRAME_INVALID", "status frame mismatch")
    if status_payload.get("free_semantics") != \
            "aerially_observed_geometric_free":
        raise AerialSnapshotError("AERIAL_FREE_SEMANTICS_INVALID")
    if status_payload.get("ray_carving_enabled") is not False:
        raise AerialSnapshotError("AERIAL_RAY_CARVING_FORBIDDEN")

    stamp_ns = _integer(grid.stamp_ns, "AERIAL_GRID_INVALID", "map stamp")
    if _status_stamp_ns(status_payload.get("source_stamp")) != stamp_ns:
        raise AerialSnapshotError("AERIAL_PAIR_KEY_MISMATCH")
    _validate_age(stamp_ns, now_ns, max_age_ns, future_tolerance_ns,
                  "AERIAL_MAP_STALE", "AERIAL_MAP_FUTURE", "measurement")
    _validate_age(map_received_ns, now_ns, max_age_ns, future_tolerance_ns,
                  "AERIAL_MAP_STALE", "AERIAL_MAP_FUTURE", "map receipt")
    _validate_age(status_received_ns, now_ns, max_age_ns, future_tolerance_ns,
                  "AERIAL_MAP_STALE", "AERIAL_MAP_FUTURE", "status receipt")

    width = _integer(grid.width, "AERIAL_GRID_INVALID", "width")
    height = _integer(grid.height, "AERIAL_GRID_INVALID", "height")
    resolution = _finite(grid.resolution, "AERIAL_GRID_INVALID", "resolution")
    origin_x = _finite(grid.origin_x, "AERIAL_GRID_INVALID", "origin_x")
    origin_y = _finite(grid.origin_y, "AERIAL_GRID_INVALID", "origin_y")
    origin_z = _finite(grid.origin_z, "AERIAL_MAP_ORIGIN_INVALID", "origin_z")
    if width <= 0 or height <= 0 or resolution <= 0.0:
        raise AerialSnapshotError("AERIAL_GRID_INVALID", "invalid dimensions")
    try:
        data = tuple(_integer(
            value, "AERIAL_GRID_INVALID", "occupancy value")
            for value in grid.data)
    except (TypeError, ValueError, OverflowError):
        raise AerialSnapshotError("AERIAL_GRID_INVALID", "invalid data")
    if len(data) != width * height or any(value not in VALID_VALUES for value in data):
        raise AerialSnapshotError("AERIAL_GRID_INVALID", "invalid data")
    planarity_tolerance = _finite(
        planarity_tolerance, "AERIAL_MAP_ORIGIN_INVALID", "planarity tolerance")
    if planarity_tolerance < 0.0 or abs(origin_z) > planarity_tolerance:
        raise AerialSnapshotError("AERIAL_MAP_ORIGIN_INVALID")
    _planar_origin_yaw(grid.origin_quaternion, planarity_tolerance)

    map_center_tolerance = _finite(
        map_center_tolerance, "AERIAL_MAP_CENTER_MISMATCH", "map center tolerance")
    if map_center_tolerance < 0.0:
        raise AerialSnapshotError("AERIAL_MAP_CENTER_MISMATCH")
    status_origin = status_payload.get("map_origin")
    if not isinstance(status_origin, (list, tuple)) or len(status_origin) != 2:
        raise AerialSnapshotError(
            "AERIAL_MAP_CENTER_MISMATCH", "status map origin missing")
    status_origin_xy = tuple(_finite(
        value, "AERIAL_MAP_CENTER_MISMATCH", "status map origin")
        for value in status_origin)
    status_width = _integer(
        status_payload.get("map_width"),
        "AERIAL_MAP_CENTER_MISMATCH", "status map width")
    status_height = _integer(
        status_payload.get("map_height"),
        "AERIAL_MAP_CENTER_MISMATCH", "status map height")
    status_resolution = _finite(
        status_payload.get("map_resolution"),
        "AERIAL_MAP_CENTER_MISMATCH", "status map resolution")
    if status_width != width or status_height != height or math.hypot(
            status_origin_xy[0] - origin_x,
            status_origin_xy[1] - origin_y) > map_center_tolerance or abs(
                status_resolution - resolution) > map_center_tolerance:
        raise AerialSnapshotError(
            "AERIAL_MAP_CENTER_MISMATCH", "grid/status metadata differ")

    task = status_payload.get("task_center")
    if not isinstance(task, (list, tuple)) or len(task) < 2:
        raise AerialSnapshotError("AERIAL_TASK_CENTER_INVALID")
    task_xy = tuple(_finite(
        task[index], "AERIAL_TASK_CENTER_INVALID", "task_center")
        for index in range(2))
    if len(task) >= 3:
        _finite(task[2], "AERIAL_TASK_CENTER_INVALID", "task_center z")
    map_center = (
        origin_x + width * resolution * 0.5,
        origin_y + height * resolution * 0.5,
    )
    if expected_task_center_xy is None:
        raise AerialSnapshotError("AERIAL_TF_MISSING", "Brick task center unavailable")
    if len(expected_task_center_xy) != 2:
        raise AerialSnapshotError("AERIAL_TASK_CENTER_INVALID")
    expected_xy = tuple(_finite(
        value, "AERIAL_TASK_CENTER_INVALID", "expected task center")
        for value in expected_task_center_xy)
    status_task_error = math.hypot(
        expected_xy[0] - task_xy[0], expected_xy[1] - task_xy[1])
    map_task_error = math.hypot(
        expected_xy[0] - map_center[0], expected_xy[1] - map_center[1])
    task_error = max(status_task_error, map_task_error)
    task_center_tolerance = _finite(
        task_center_tolerance, "AERIAL_TASK_CENTER_INVALID", "task tolerance")
    if task_center_tolerance < 0.0 or task_error > task_center_tolerance:
        raise AerialSnapshotError(
            "AERIAL_TASK_CENTER_MISMATCH", "error={:.6f}".format(task_error))

    return AerialGridSnapshot(
        stamp_ns=stamp_ns,
        frame_id=expected_frame,
        width=width,
        height=height,
        resolution=resolution,
        origin_x=origin_x,
        origin_y=origin_y,
        data=data,
        task_center_xy=task_xy,
        task_center_error=task_error,
        map_received_ns=int(map_received_ns),
        status_received_ns=int(status_received_ns),
        status_reason=str(status_payload.get("reason", "")),
        status_stamp_ns=stamp_ns,
        pair_key_exact=True,
    )


def _transform_pose(pose, transform):
    x, y, yaw = pose
    cosine = math.cos(transform.yaw)
    sine = math.sin(transform.yaw)
    return (
        transform.x + cosine * x - sine * y,
        transform.y + sine * x + cosine * y,
        normalize_angle(transform.yaw + yaw),
    )


def _transform_footprint(footprint, pose):
    cosine = math.cos(pose[2])
    sine = math.sin(pose[2])
    return tuple((
        pose[0] + cosine * point[0] - sine * point[1],
        pose[1] + sine * point[0] + cosine * point[1],
    ) for point in footprint)


def _project(vertices, axis):
    values = tuple(point[0] * axis[0] + point[1] * axis[1]
                   for point in vertices)
    return min(values), max(values)


def _polygons_overlap(first, second):
    axes = [(1.0, 0.0), (0.0, 1.0)]
    for polygon in (first, second):
        for index, start in enumerate(polygon):
            end = polygon[(index + 1) % len(polygon)]
            axis = (-(end[1] - start[1]), end[0] - start[0])
            if abs(axis[0]) > 1e-15 or abs(axis[1]) > 1e-15:
                axes.append(axis)
    for axis in axes:
        first_min, first_max = _project(first, axis)
        second_min, second_max = _project(second, axis)
        if first_max < second_min or second_max < first_min:
            return False
    return True


def _validated_footprint(footprint):
    try:
        points = tuple(tuple(float(value) for value in point) for point in footprint)
    except (TypeError, ValueError):
        raise AerialSnapshotError("AERIAL_EVALUATION_INVALID", "invalid footprint")
    if len(points) < 3 or any(len(point) != 2 for point in points) or not all(
            math.isfinite(value) for point in points for value in point):
        raise AerialSnapshotError("AERIAL_EVALUATION_INVALID", "invalid footprint")
    area = abs(sum(
        points[index][0] * points[(index + 1) % len(points)][1] -
        points[(index + 1) % len(points)][0] * points[index][1]
        for index in range(len(points))) * 0.5)
    if area <= 1e-12:
        raise AerialSnapshotError("AERIAL_EVALUATION_INVALID", "degenerate footprint")
    return points


def _covered_cells(snapshot, vertices):
    resolution = snapshot.resolution
    minimum_column = int(math.floor(
        (min(point[0] for point in vertices) - snapshot.origin_x) / resolution))
    maximum_column = int(math.floor(
        (max(point[0] for point in vertices) - snapshot.origin_x) / resolution))
    minimum_row = int(math.floor(
        (min(point[1] for point in vertices) - snapshot.origin_y) / resolution))
    maximum_row = int(math.floor(
        (max(point[1] for point in vertices) - snapshot.origin_y) / resolution))
    result = set()
    for row in range(minimum_row, maximum_row + 1):
        cell_y = snapshot.origin_y + row * resolution
        for column in range(minimum_column, maximum_column + 1):
            cell_x = snapshot.origin_x + column * resolution
            cell = (
                (cell_x, cell_y),
                (cell_x, cell_y + resolution),
                (cell_x + resolution, cell_y + resolution),
                (cell_x + resolution, cell_y),
            )
            if _polygons_overlap(vertices, cell):
                result.add((row, column))
    return result


class AerialEvidenceEvaluator:
    """Evaluate M5 column evidence without replacing Ground safety gates."""

    def __init__(self, free_reward, unknown_penalty):
        self.free_reward = _finite(
            free_reward, "AERIAL_EVALUATION_INVALID", "free reward")
        self.unknown_penalty = _finite(
            unknown_penalty, "AERIAL_EVALUATION_INVALID", "unknown penalty")
        if self.free_reward < 0.0 or self.unknown_penalty < 0.0:
            raise AerialSnapshotError(
                "AERIAL_EVALUATION_INVALID", "adjustment bounds must be non-negative")

    def evaluate(self, snapshot, path, padded_footprint, planar_transform,
                 linear_step, angular_step, task_center_error,
                 transform_stamp_ns, target_pose, target_size,
                 self_footprint=None):
        if not isinstance(snapshot, AerialGridSnapshot):
            raise AerialSnapshotError("AERIAL_EVALUATION_INVALID", "invalid snapshot")
        if not isinstance(planar_transform, PlanarTransform):
            raise AerialSnapshotError("AERIAL_EVALUATION_INVALID", "invalid transform")
        footprint = _validated_footprint(padded_footprint)
        try:
            dense_path = interpolate_plan_path(path, linear_step, angular_step)
        except (TypeError, ValueError) as error:
            raise AerialSnapshotError("AERIAL_EVALUATION_INVALID", str(error))
        task_center_error = _finite(
            task_center_error, "AERIAL_EVALUATION_INVALID", "task center error")
        transform_stamp_ns = _integer(
            transform_stamp_ns, "AERIAL_EVALUATION_INVALID", "transform stamp")
        if task_center_error < 0.0 or transform_stamp_ns != snapshot.stamp_ns:
            raise AerialSnapshotError(
                "AERIAL_EVALUATION_INVALID", "transform/snapshot binding mismatch")
        try:
            target_pose = tuple(float(value) for value in target_pose)
            target_size = tuple(float(value) for value in target_size)
        except (TypeError, ValueError):
            raise AerialSnapshotError(
                "AERIAL_EVALUATION_INVALID", "invalid target geometry")
        if len(target_pose) != 3 or len(target_size) != 2 or not all(
                math.isfinite(value) for value in target_pose + target_size) or \
                min(target_size) <= 0.0:
            raise AerialSnapshotError(
                "AERIAL_EVALUATION_INVALID", "invalid target geometry")

        checked_cells = set()
        for pose in dense_path:
            aerial_pose = _transform_pose(pose, planar_transform)
            checked_cells.update(_covered_cells(
                snapshot, _transform_footprint(footprint, aerial_pose)))

        # The Brick is the task target, not a traversal obstacle.  Exclude only
        # cells intersecting its known OBB; the existing Ground target sweep
        # remains the authoritative Brick-contact safety check.
        half_length = target_size[0] * 0.5
        half_width = target_size[1] * 0.5
        target_footprint = (
            (-half_length, -half_width), (-half_length, half_width),
            (half_length, half_width), (half_length, -half_width),
        )
        aerial_target_pose = _transform_pose(target_pose, planar_transform)
        target_cells = _covered_cells(
            snapshot,
            _transform_footprint(target_footprint, aerial_target_pose))
        target_excluded = checked_cells.intersection(target_cells)
        checked_cells.difference_update(target_cells)
        self_excluded = set()
        if self_footprint is not None:
            body_footprint = _validated_footprint(self_footprint)
            aerial_start_pose = _transform_pose(
                dense_path[0], planar_transform)
            self_cells = _covered_cells(
                snapshot,
                _transform_footprint(body_footprint, aerial_start_pose))
            self_excluded = checked_cells.intersection(self_cells)
            checked_cells.difference_update(self_cells)

        occupied = free = unknown = outside = 0
        for row, column in checked_cells:
            if not (0 <= row < snapshot.height and 0 <= column < snapshot.width):
                unknown += 1
                outside += 1
                continue
            value = snapshot.data[row * snapshot.width + column]
            if value == 100:
                occupied += 1
            elif value == 0:
                free += 1
            elif value == -1:
                unknown += 1
            else:
                raise AerialSnapshotError(
                    "AERIAL_GRID_INVALID", "unexpected grid value")
        total = len(checked_cells)
        if total <= 0:
            raise AerialSnapshotError("AERIAL_EVALUATION_INVALID", "empty footprint sweep")
        occupied_ratio = occupied / float(total)
        free_ratio = free / float(total)
        unknown_ratio = unknown / float(total)
        hard_reject = occupied > 0
        adjustment = None
        if not hard_reject:
            adjustment = max(
                -self.free_reward,
                min(self.unknown_penalty,
                    -self.free_reward * free_ratio +
                    self.unknown_penalty * unknown_ratio),
            )
        return AerialEvidence(
            state="REJECTED" if hard_reject else "VALID",
            reason="AERIAL_OCCUPIED" if hard_reject else "AERIAL_CLEAR",
            hard_reject=hard_reject,
            occupied_cell_count=occupied,
            free_cell_count=free,
            unknown_cell_count=unknown,
            outside_cell_count=outside,
            occupied_ratio=occupied_ratio,
            free_ratio=free_ratio,
            unknown_ratio=unknown_ratio,
            path_pose_count=len(dense_path),
            unique_cell_count=total,
            target_excluded_cell_count=len(target_excluded),
            self_excluded_cell_count=len(self_excluded),
            map_stamp_ns=snapshot.stamp_ns,
            map_frame=snapshot.frame_id,
            task_center_error=task_center_error,
            transform_stamp_ns=transform_stamp_ns,
            aerial_adjustment=adjustment,
            status_stamp_ns=snapshot.status_stamp_ns,
            pair_key_exact=snapshot.pair_key_exact,
        )
