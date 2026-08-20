"""Ground-plane fitting and height classification without ROS dependencies."""

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

import numpy as np


@dataclass(frozen=True)
class PlaneConfig:
    max_iterations: int
    distance_threshold: float
    max_tilt: float
    expected_ground_z: float
    max_ground_height_error: float
    min_inliers: int
    min_inlier_ratio: float
    max_residual: float
    random_seed: int = 0


@dataclass(frozen=True)
class PlaneModel:
    normal: np.ndarray
    offset: float


@dataclass(frozen=True)
class PlaneFitResult:
    valid: bool
    reason: str
    plane: Optional[PlaneModel]
    input_count: int
    inlier_count: int
    inlier_ratio: float
    residual: float
    tilt: float
    center_height: float


@dataclass(frozen=True)
class ClassifiedPoints:
    ground_indices: np.ndarray
    obstacle_indices: np.ndarray
    ignored_indices: np.ndarray
    heights: np.ndarray


class PointCloudWindow:
    """Bounded measurement-time point window for robust plane support."""

    def __init__(self, window: float):
        if not math.isfinite(float(window)) or float(window) <= 0.0:
            raise ValueError("window must be finite and positive")
        self.window = float(window)
        self._frames: List[Tuple[float, np.ndarray]] = []

    @property
    def frame_count(self) -> int:
        return len(self._frames)

    def reset(self) -> None:
        self._frames = []

    def add(self, stamp: float, points: np.ndarray) -> np.ndarray:
        stamp = float(stamp)
        points = np.asarray(points, dtype=np.float64)
        if not math.isfinite(stamp) or stamp <= 0.0:
            raise ValueError("point cloud stamp must be finite and positive")
        if points.ndim != 2 or points.shape[1:] != (3,):
            raise ValueError("point cloud must have shape (N, 3)")
        if not np.all(np.isfinite(points)):
            raise ValueError("point cloud must be finite")
        self._frames.append((stamp, np.array(points, copy=True)))
        cutoff = stamp - self.window
        self._frames = [
            frame for frame in self._frames if cutoff <= frame[0] <= stamp
        ]
        if not self._frames:
            return np.empty((0, 3), dtype=np.float64)
        return np.vstack([frame[1] for frame in self._frames])


def _invalid_result(reason: str, input_count: int) -> PlaneFitResult:
    return PlaneFitResult(
        valid=False,
        reason=reason,
        plane=None,
        input_count=input_count,
        inlier_count=0,
        inlier_ratio=0.0,
        residual=float("inf"),
        tilt=float("inf"),
        center_height=float("nan"),
    )


def _normalise_plane(normal: np.ndarray, offset: float) -> Tuple[np.ndarray, float]:
    norm = float(np.linalg.norm(normal))
    if not math.isfinite(norm) or norm <= 1e-12:
        raise ValueError("degenerate plane normal")
    normal = np.asarray(normal, dtype=np.float64) / norm
    offset = float(offset) / norm
    if normal[2] < 0.0:
        normal = -normal
        offset = -offset
    return normal, offset


def _plane_metrics(
    points: np.ndarray,
    normal: np.ndarray,
    offset: float,
    center_xy: Sequence[float],
    distance_threshold: float,
) -> Tuple[np.ndarray, float, float, float]:
    distances = np.abs(points.dot(normal) + offset)
    inliers = distances <= distance_threshold
    residual = (
        float(np.sqrt(np.mean(np.square(distances[inliers]))))
        if np.any(inliers)
        else float("inf")
    )
    tilt = float(math.acos(float(np.clip(normal[2], -1.0, 1.0))))
    if abs(float(normal[2])) <= 1e-12:
        center_height = float("inf")
    else:
        center_height = float(
            -(normal[0] * float(center_xy[0])
              + normal[1] * float(center_xy[1]) + offset) / normal[2]
        )
    return inliers, residual, tilt, center_height


def fit_ground_plane(
    points: np.ndarray,
    center_xy: Sequence[float],
    config: PlaneConfig,
) -> PlaneFitResult:
    """Fit a near-horizontal plane using deterministic RANSAC and SVD."""
    points = np.asarray(points, dtype=np.float64)
    if points.ndim != 2 or points.shape[1:] != (3,):
        return _invalid_result("INVALID_POINT_SHAPE", 0)
    points = points[np.all(np.isfinite(points), axis=1)]
    input_count = int(points.shape[0])
    if input_count < max(3, int(config.min_inliers)):
        return _invalid_result("INSUFFICIENT_GROUND_SUPPORT", input_count)
    if len(center_xy) != 2 or not np.all(np.isfinite(center_xy)):
        return _invalid_result("INVALID_TASK_CENTER", input_count)

    # RANSAC samples only points in the configured world-height band around
    # the expected ground.  Dense vertical structures can otherwise dominate
    # random triples even though a valid horizontal ground plane is present.
    # Candidate support and all final quality metrics are still evaluated
    # against the complete input cloud.
    seed_height_tolerance = min(
        float(config.max_ground_height_error),
        2.0 * float(config.distance_threshold),
    )
    seed_indices = np.flatnonzero(
        np.abs(points[:, 2] - float(config.expected_ground_z))
        <= seed_height_tolerance
    )
    if seed_indices.size < 3:
        return _invalid_result("INSUFFICIENT_GROUND_SUPPORT", input_count)

    rng = np.random.RandomState(int(config.random_seed))
    best_supported = None
    best_any = None
    saw_tilt_rejection = False
    for _ in range(int(config.max_iterations)):
        indices = rng.choice(seed_indices, size=3, replace=False)
        first, second, third = points[indices]
        normal = np.cross(second - first, third - first)
        try:
            normal, offset = _normalise_plane(normal, -float(np.dot(normal, first)))
        except ValueError:
            continue
        inliers, residual, tilt, center_height = _plane_metrics(
            points, normal, offset, center_xy, config.distance_threshold
        )
        if tilt > config.max_tilt:
            saw_tilt_rejection = True
            continue
        if abs(center_height - config.expected_ground_z) > config.max_ground_height_error:
            continue
        count = int(np.count_nonzero(inliers))
        candidate = (count, residual, tilt, center_height, normal, offset, inliers)
        if (
            best_any is None
            or (count, -residual) > (best_any[0], -best_any[1])
        ):
            best_any = candidate
        ratio = float(count) / float(input_count)
        if count >= config.min_inliers and ratio >= config.min_inlier_ratio:
            # Once a candidate has the configured minimum support, prefer the
            # cleanest near-horizontal ground explanation over raw point
            # count.  A dense wall base or obstacle top must not outvote a
            # lower-noise ground plane merely because it contributes more
            # returns.
            score = (
                -residual,
                -tilt,
                -abs(center_height - config.expected_ground_z),
                count,
            )
            if best_supported is None or score > best_supported[0]:
                best_supported = (score, candidate)

    best = best_supported[1] if best_supported is not None else best_any

    if best is None:
        if not saw_tilt_rejection:
            try:
                centroid = np.mean(points, axis=0)
                _, _, vh = np.linalg.svd(points - centroid, full_matrices=False)
                dominant_normal, _ = _normalise_plane(
                    vh[-1], -float(np.dot(vh[-1], centroid))
                )
                dominant_tilt = float(
                    math.acos(float(np.clip(dominant_normal[2], -1.0, 1.0)))
                )
                saw_tilt_rejection = dominant_tilt > config.max_tilt
            except (ValueError, np.linalg.LinAlgError):
                pass
        reason = "GROUND_TILT" if saw_tilt_rejection else "GROUND_PLANE_INVALID"
        return _invalid_result(reason, input_count)

    _, _, _, _, _, _, initial_inliers = best
    support = points[initial_inliers]
    if support.shape[0] < max(3, int(config.min_inliers)):
        return _invalid_result("INSUFFICIENT_GROUND_SUPPORT", input_count)

    centroid = np.mean(support, axis=0)
    try:
        _, _, vh = np.linalg.svd(support - centroid, full_matrices=False)
        normal, offset = _normalise_plane(vh[-1], -float(np.dot(vh[-1], centroid)))
    except (ValueError, np.linalg.LinAlgError):
        return _invalid_result("GROUND_PLANE_INVALID", input_count)

    inliers, residual, tilt, center_height = _plane_metrics(
        points, normal, offset, center_xy, config.distance_threshold
    )
    inlier_count = int(np.count_nonzero(inliers))
    inlier_ratio = float(inlier_count) / float(input_count)
    if tilt > config.max_tilt:
        return _invalid_result("GROUND_TILT", input_count)
    if abs(center_height - config.expected_ground_z) > config.max_ground_height_error:
        return _invalid_result("GROUND_HEIGHT", input_count)
    if inlier_count < config.min_inliers or inlier_ratio < config.min_inlier_ratio:
        return _invalid_result("INSUFFICIENT_GROUND_SUPPORT", input_count)
    if not math.isfinite(residual) or residual > config.max_residual:
        return _invalid_result("GROUND_RESIDUAL", input_count)

    return PlaneFitResult(
        valid=True,
        reason="VALID",
        plane=PlaneModel(normal=normal, offset=offset),
        input_count=input_count,
        inlier_count=inlier_count,
        inlier_ratio=inlier_ratio,
        residual=residual,
        tilt=tilt,
        center_height=center_height,
    )


def classify_by_height(
    points: np.ndarray,
    plane: PlaneModel,
    ground_tolerance: float,
    min_obstacle_height: float,
    max_obstacle_height: float,
) -> ClassifiedPoints:
    """Classify finite points by signed distance above an accepted plane."""
    if min_obstacle_height <= ground_tolerance:
        raise ValueError("obstacle height must exceed ground tolerance")
    if max_obstacle_height <= min_obstacle_height:
        raise ValueError("maximum obstacle height must exceed minimum")
    points = np.asarray(points, dtype=np.float64)
    if points.ndim != 2 or points.shape[1:] != (3,):
        raise ValueError("points must have shape (N, 3)")
    normal, offset = _normalise_plane(plane.normal, plane.offset)
    finite = np.all(np.isfinite(points), axis=1)
    heights = np.full(points.shape[0], np.nan, dtype=np.float64)
    heights[finite] = points[finite].dot(normal) + offset
    ground_mask = finite & (np.abs(heights) <= ground_tolerance)
    obstacle_mask = (
        finite
        & (heights >= min_obstacle_height)
        & (heights <= max_obstacle_height)
    )
    selected = ground_mask | obstacle_mask
    return ClassifiedPoints(
        ground_indices=np.flatnonzero(ground_mask),
        obstacle_indices=np.flatnonzero(obstacle_mask),
        ignored_indices=np.flatnonzero(~selected),
        heights=heights,
    )
