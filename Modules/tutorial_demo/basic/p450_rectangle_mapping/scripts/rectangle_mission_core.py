#!/usr/bin/env python3
"""ROS-independent state and geometry helpers for the rectangle mapping demo."""

from dataclasses import dataclass
from enum import Enum
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np


Point3 = Tuple[float, float, float]


class MissionState(Enum):
    PREFLIGHT = "preflight"
    ARMING = "arming"
    ENTER_COMMAND_CONTROL = "enter_command_control"
    TAKEOFF = "takeoff"
    WAYPOINT = "waypoint"
    LANDING = "landing"
    SAVING = "saving"
    COMPLETE = "complete"
    ABORTING = "aborting"
    ABORTED = "aborted"


@dataclass(frozen=True)
class MissionConfig:
    side_length: float = 4.0
    flight_height: float = 1.5
    route_origin_x: float = 0.0
    route_origin_y: float = -1.0
    arrival_tolerance: float = 0.30
    corner_hover_time: float = 2.0
    waypoint_timeout: float = 30.0


def build_rectangle_waypoints(
    side_length: float, height: float, origin_x: float = 0.0, origin_y: float = -1.0
) -> List[Point3]:
    """Return a closed, counter-clockwise ENU rectangle at a safe origin."""
    side = float(side_length)
    z = float(height)
    x = float(origin_x)
    y = float(origin_y)
    if side <= 0.0:
        raise ValueError("side_length must be positive")
    if z <= 0.0:
        raise ValueError("height must be positive")
    return [
        (x, y, z),
        (x + side, y, z),
        (x + side, y + side, z),
        (x, y + side, z),
        (x, y, z),
    ]


class RectangleMission:
    """Track rectangle waypoint dwell and timeout behavior."""

    def __init__(self, config: MissionConfig):
        self.config = config
        self.waypoints = build_rectangle_waypoints(
            config.side_length, config.flight_height,
            config.route_origin_x, config.route_origin_y,
        )
        self.state = MissionState.PREFLIGHT
        self.waypoint_index = 0
        self.waypoint_started_at: Optional[float] = None
        self.arrival_started_at: Optional[float] = None
        self.failure_reason = ""

    @property
    def current_waypoint(self) -> Point3:
        return self.waypoints[min(self.waypoint_index, len(self.waypoints) - 1)]

    def begin_route(self, now: float) -> None:
        self.state = MissionState.WAYPOINT
        self.waypoint_index = 0
        self.waypoint_started_at = float(now)
        self.arrival_started_at = None
        self.failure_reason = ""

    def request_abort(self, reason: str) -> None:
        self.state = MissionState.ABORTING
        self.failure_reason = reason
        self.arrival_started_at = None

    def observe_position(self, position: Sequence[float], now: float) -> bool:
        """Observe a position; return True exactly when a waypoint completes."""
        if self.state != MissionState.WAYPOINT:
            return False
        now = float(now)
        if (
            self.waypoint_started_at is not None
            and now - self.waypoint_started_at > self.config.waypoint_timeout
        ):
            self.request_abort("waypoint_timeout")
            return False

        distance = float(
            np.linalg.norm(
                np.asarray(position, dtype=float)
                - np.asarray(self.current_waypoint, dtype=float)
            )
        )
        if distance > self.config.arrival_tolerance:
            self.arrival_started_at = None
            return False

        if self.arrival_started_at is None:
            self.arrival_started_at = now
            return False
        if now - self.arrival_started_at < self.config.corner_hover_time:
            return False

        self.waypoint_index += 1
        self.arrival_started_at = None
        self.waypoint_started_at = now
        if self.waypoint_index >= len(self.waypoints):
            self.state = MissionState.LANDING
        return True


def rigid_align(measured: Sequence[Sequence[float]], reference: Sequence[Sequence[float]]) -> np.ndarray:
    """Rigidly align measured 3-D row vectors to reference without scale."""
    source = np.asarray(measured, dtype=float)
    target = np.asarray(reference, dtype=float)
    if source.shape != target.shape or source.ndim != 2 or source.shape[1] != 3:
        raise ValueError("measured and reference must have the same Nx3 shape")
    if len(source) < 3:
        raise ValueError("at least three samples are required for rigid alignment")

    source_center = source.mean(axis=0)
    target_center = target.mean(axis=0)
    source_zero = source - source_center
    target_zero = target - target_center
    covariance = source_zero.T.dot(target_zero)
    left, _, right_t = np.linalg.svd(covariance)
    rotation = right_t.T.dot(left.T)
    if np.linalg.det(rotation) < 0.0:
        right_t[-1, :] *= -1.0
        rotation = right_t.T.dot(left.T)
    return (rotation.dot(source_zero.T)).T + target_center


def _closure_error(points: np.ndarray) -> float:
    if len(points) < 2:
        return float("nan")
    return float(np.linalg.norm(points[-1] - points[0]))


def compute_metrics(
    px4_points: Sequence[Sequence[float]],
    fast_lio_points: Sequence[Sequence[float]],
    ground_truth_points: Sequence[Sequence[float]],
) -> Dict[str, float]:
    """Compute closure errors and rigidly aligned FAST-LIO trajectory RMSE."""
    px4 = np.asarray(px4_points, dtype=float)
    fast_lio = np.asarray(fast_lio_points, dtype=float)
    truth = np.asarray(ground_truth_points, dtype=float)
    count = min(len(fast_lio), len(truth))
    rmse = float("nan")
    if count >= 3:
        aligned = rigid_align(fast_lio[:count], truth[:count])
        rmse = float(np.sqrt(np.mean(np.sum((aligned - truth[:count]) ** 2, axis=1))))
    return {
        "px4_closure_error_m": _closure_error(px4),
        "fast_lio_closure_error_m": _closure_error(fast_lio),
        "ground_truth_closure_error_m": _closure_error(truth),
        "fast_lio_aligned_rmse_m": rmse,
    }
