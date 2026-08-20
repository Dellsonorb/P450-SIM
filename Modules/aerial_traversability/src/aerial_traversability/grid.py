"""Conservative endpoint-column evidence for local aerial BEV maps."""

from dataclasses import dataclass
import math
from typing import List, Sequence, Tuple

import numpy as np


@dataclass(frozen=True)
class GridSpec:
    width: float
    height: float
    resolution: float

    def __post_init__(self):
        for name, value in (
            ("width", self.width),
            ("height", self.height),
            ("resolution", self.resolution),
        ):
            if not math.isfinite(float(value)) or float(value) <= 0.0:
                raise ValueError("{} must be finite and positive".format(name))
        width_cells = self.width / self.resolution
        height_cells = self.height / self.resolution
        if abs(width_cells - round(width_cells)) > 1e-6:
            raise ValueError("width must be divisible by resolution")
        if abs(height_cells - round(height_cells)) > 1e-6:
            raise ValueError("height must be divisible by resolution")

    @property
    def width_cells(self) -> int:
        return int(round(self.width / self.resolution))

    @property
    def height_cells(self) -> int:
        return int(round(self.height / self.resolution))

    @property
    def cell_count(self) -> int:
        return self.width_cells * self.height_cells


def _point_array(points: np.ndarray) -> np.ndarray:
    array = np.asarray(points, dtype=np.float64)
    if array.ndim != 2 or array.shape[1:] != (3,):
        raise ValueError("evidence points must have shape (N, 3)")
    array = np.array(array, dtype=np.float64, copy=True)
    array.setflags(write=False)
    return array


@dataclass(frozen=True)
class EvidenceFrame:
    stamp: float
    ground: np.ndarray
    obstacle: np.ndarray

    def __post_init__(self):
        if not math.isfinite(float(self.stamp)) or float(self.stamp) <= 0.0:
            raise ValueError("evidence stamp must be finite and positive")
        object.__setattr__(self, "ground", _point_array(self.ground))
        object.__setattr__(self, "obstacle", _point_array(self.obstacle))


@dataclass(frozen=True)
class GridResult:
    values: np.ndarray
    ground_counts: np.ndarray
    obstacle_counts: np.ndarray
    origin_x: float
    origin_y: float
    resolution: float
    width_cells: int
    height_cells: int
    frame_count: int
    newest_stamp: float

    @property
    def free_count(self) -> int:
        return int(np.count_nonzero(self.values == 0))

    @property
    def occupied_count(self) -> int:
        return int(np.count_nonzero(self.values == 100))

    @property
    def unknown_count(self) -> int:
        return int(np.count_nonzero(self.values == -1))


class ColumnEvidenceGrid:
    """Aggregate only observed endpoint columns; never infer ray free space."""

    def __init__(
        self,
        spec: GridSpec,
        min_ground_points: int,
        min_obstacle_points: int,
        window: float,
    ):
        if int(min_ground_points) != min_ground_points or min_ground_points <= 0:
            raise ValueError("min_ground_points must be a positive integer")
        if int(min_obstacle_points) != min_obstacle_points or min_obstacle_points <= 0:
            raise ValueError("min_obstacle_points must be a positive integer")
        if not math.isfinite(float(window)) or window <= 0.0:
            raise ValueError("window must be finite and positive")
        self.spec = spec
        self.min_ground_points = int(min_ground_points)
        self.min_obstacle_points = int(min_obstacle_points)
        self.window = float(window)
        self._frames: List[EvidenceFrame] = []

    def add(self, frame: EvidenceFrame) -> None:
        if not isinstance(frame, EvidenceFrame):
            raise TypeError("frame must be EvidenceFrame")
        self._frames.append(frame)

    def reset(self) -> None:
        self._frames = []

    def _active_frames(self, now: float) -> List[EvidenceFrame]:
        if not math.isfinite(float(now)) or now <= 0.0:
            raise ValueError("render time must be finite and positive")
        cutoff = float(now) - self.window
        self._frames = [
            frame for frame in self._frames if cutoff <= frame.stamp <= float(now)
        ]
        return self._frames

    def _counts(
        self,
        points: np.ndarray,
        origin_x: float,
        origin_y: float,
    ) -> np.ndarray:
        if points.shape[0] == 0:
            return np.zeros(self.spec.cell_count, dtype=np.int32)
        columns = np.floor(
            (points[:, 0] - origin_x) / self.spec.resolution
        ).astype(np.int64)
        rows = np.floor(
            (points[:, 1] - origin_y) / self.spec.resolution
        ).astype(np.int64)
        finite = np.all(np.isfinite(points), axis=1)
        valid = (
            finite
            & (columns >= 0)
            & (columns < self.spec.width_cells)
            & (rows >= 0)
            & (rows < self.spec.height_cells)
        )
        linear = rows[valid] * self.spec.width_cells + columns[valid]
        return np.bincount(linear, minlength=self.spec.cell_count).astype(np.int32)

    def render(self, now: float, center: Sequence[float]) -> GridResult:
        if len(center) != 2 or not np.all(np.isfinite(center)):
            raise ValueError("center must contain two finite coordinates")
        origin_x = float(center[0]) - self.spec.width / 2.0
        origin_y = float(center[1]) - self.spec.height / 2.0
        frames = self._active_frames(now)
        ground_counts = np.zeros(self.spec.cell_count, dtype=np.int32)
        obstacle_counts = np.zeros(self.spec.cell_count, dtype=np.int32)
        for frame in frames:
            ground_counts += self._counts(frame.ground, origin_x, origin_y)
            obstacle_counts += self._counts(frame.obstacle, origin_x, origin_y)

        values = np.full(self.spec.cell_count, -1, dtype=np.int8)
        values[ground_counts >= self.min_ground_points] = 0
        values[obstacle_counts >= self.min_obstacle_points] = 100
        shape = (self.spec.height_cells, self.spec.width_cells)
        newest_stamp = max((frame.stamp for frame in frames), default=0.0)
        return GridResult(
            values=values.reshape(shape),
            ground_counts=ground_counts.reshape(shape),
            obstacle_counts=obstacle_counts.reshape(shape),
            origin_x=origin_x,
            origin_y=origin_y,
            resolution=self.spec.resolution,
            width_cells=self.spec.width_cells,
            height_cells=self.spec.height_cells,
            frame_count=len(frames),
            newest_stamp=float(newest_stamp),
        )
