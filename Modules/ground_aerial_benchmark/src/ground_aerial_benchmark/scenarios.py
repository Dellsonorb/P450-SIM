"""Strict scenario loading and geometry checks for the paired M3 benchmark."""

from dataclasses import dataclass
import hashlib
import json
import math
import pathlib

import yaml


class ScenarioError(ValueError):
    pass


def _finite_vector(value, length, name):
    if (not isinstance(value, (list, tuple)) or len(value) != length or
            not all(math.isfinite(float(item)) for item in value)):
        raise ScenarioError("{} must contain {} finite values".format(
            name, length))
    return tuple(float(item) for item in value)


def _point_inside_box_xy(point, pose, size, padding=0.0):
    cosine = math.cos(-pose[3])
    sine = math.sin(-pose[3])
    dx = point[0] - pose[0]
    dy = point[1] - pose[1]
    local_x = cosine * dx - sine * dy
    local_y = sine * dx + cosine * dy
    return bool(
        abs(local_x) <= size[0] * 0.5 + padding and
        abs(local_y) <= size[1] * 0.5 + padding)


def _segment_intersects_box(start, end, pose, size):
    """Conservative 3-D segment/box sampling for scenario preflight."""
    steps = 300
    cosine = math.cos(-pose[3])
    sine = math.sin(-pose[3])
    for index in range(steps + 1):
        ratio = float(index) / steps
        x = start[0] + ratio * (end[0] - start[0])
        y = start[1] + ratio * (end[1] - start[1])
        z = start[2] + ratio * (end[2] - start[2])
        dx = x - pose[0]
        dy = y - pose[1]
        local_x = cosine * dx - sine * dy
        local_y = sine * dx + cosine * dy
        if (abs(local_x) <= size[0] * 0.5 and
                abs(local_y) <= size[1] * 0.5 and
                abs(z - pose[2]) <= size[2] * 0.5):
            return True
    return False


def _rectangle_axes(yaw):
    return ((math.cos(yaw), math.sin(yaw)),
            (-math.sin(yaw), math.cos(yaw)))


def _oriented_rectangles_intersect(first_pose, first_size,
                                   second_pose, second_size):
    """Separating-axis test for two closed oriented XY rectangles."""
    first_axes = _rectangle_axes(first_pose[2])
    second_axes = _rectangle_axes(second_pose[2])
    offset = (second_pose[0] - first_pose[0],
              second_pose[1] - first_pose[1])
    for axis in first_axes + second_axes:
        distance = abs(offset[0] * axis[0] + offset[1] * axis[1])
        first_radius = sum(
            first_size[index] * 0.5 *
            abs(first_axes[index][0] * axis[0] +
                first_axes[index][1] * axis[1])
            for index in range(2))
        second_radius = sum(
            second_size[index] * 0.5 *
            abs(second_axes[index][0] * axis[0] +
                second_axes[index][1] * axis[1])
            for index in range(2))
        if distance > first_radius + second_radius:
            return False
    return True


def _normalize_angle(value):
    return math.atan2(math.sin(value), math.cos(value))


@dataclass(frozen=True)
class Occluder:
    model: str
    pose: tuple
    size: tuple

    def as_document(self):
        return {
            "model": self.model,
            "pose": list(self.pose),
            "size": list(self.size),
        }


@dataclass(frozen=True)
class BenchmarkScenario:
    scenario_id: str
    difficulty: str
    bunker_pose: tuple
    brick_pose: tuple
    p450_initial: tuple
    viewpoint_world_pose: tuple
    viewpoint_command_pose: tuple
    occluder: object

    def as_document(self):
        return {
            "id": self.scenario_id,
            "difficulty": self.difficulty,
            "bunker_pose": list(self.bunker_pose),
            "brick_pose": list(self.brick_pose),
            "p450_initial": list(self.p450_initial),
            "viewpoint_world_pose": list(self.viewpoint_world_pose),
            "viewpoint_command_pose": list(self.viewpoint_command_pose),
            "occluder": (None if self.occluder is None
                           else self.occluder.as_document()),
        }

    def p450_visibility_clear(self):
        if self.occluder is None:
            return True
        camera = self.viewpoint_world_pose[:3]
        brick = self.brick_pose[:3]
        return not _segment_intersects_box(
            camera, brick, self.occluder.pose, self.occluder.size)

    def p450_camera_heading_errors(self):
        """Camera-relative bearings for the brick and red/orange Ground robot."""
        p450 = self.viewpoint_world_pose
        brick_heading = math.atan2(
            self.brick_pose[1] - p450[1], self.brick_pose[0] - p450[0])
        bunker_heading = math.atan2(
            self.bunker_pose[1] - p450[1], self.bunker_pose[0] - p450[0])
        def error(heading):
            return abs(math.atan2(
                math.sin(heading - p450[3]), math.cos(heading - p450[3])))
        return error(brick_heading), error(bunker_heading)

    def occluder_brick_xy_clearance(self):
        """Distance from brick centre to the oriented occluder box edge."""
        if self.occluder is None:
            return float("inf")
        pose = self.occluder.pose
        cosine = math.cos(-pose[3])
        sine = math.sin(-pose[3])
        dx = self.brick_pose[0] - pose[0]
        dy = self.brick_pose[1] - pose[1]
        local_x = cosine * dx - sine * dy
        local_y = sine * dx + cosine * dy
        outside_x = max(0.0, abs(local_x) - self.occluder.size[0] * 0.5)
        outside_y = max(0.0, abs(local_y) - self.occluder.size[1] * 0.5)
        return math.hypot(outside_x, outside_y)

    def initial_geometry_clear(self):
        bunker = self.bunker_pose
        brick = self.brick_pose
        p450 = self.p450_initial
        if math.hypot(brick[0] - bunker[0], brick[1] - bunker[1]) <= 0.75:
            return False
        if math.hypot(p450[0] - bunker[0], p450[1] - bunker[1]) <= 1.15:
            return False
        if math.hypot(p450[0] - brick[0], p450[1] - brick[1]) <= 0.80:
            return False
        if self.occluder is None:
            return True
        if _point_inside_box_xy(
                bunker[:2], self.occluder.pose, self.occluder.size, 0.63):
            return False
        # The wall sits close to the brick but may not overlap its 24 cm body.
        if _point_inside_box_xy(
                brick[:2], self.occluder.pose, self.occluder.size, 0.115):
            return False
        return True

    def has_nominal_safe_approach(self):
        if self.occluder is None:
            return True
        # Frozen downstream uses arm_offset_x + work_distance = 0.82 m.
        headings = (0.0, math.pi, math.pi / 2.0, -math.pi / 2.0,
                    self.brick_pose[3], self.brick_pose[3] + math.pi)
        for heading in headings:
            candidate = (
                self.brick_pose[0] - math.cos(heading) * 0.82,
                self.brick_pose[1] - math.sin(heading) * 0.82,
            )
            # Circumscribed padded BUNKER footprint is intentionally
            # conservative for scenario admission.
            if not _point_inside_box_xy(
                    candidate, self.occluder.pose, self.occluder.size, 0.64):
                return True
        return False

    def _frozen_candidates(self):
        """Mirror the frozen Ground candidate geometry used by M3."""
        dx = self.brick_pose[0] - self.bunker_pose[0]
        dy = self.brick_pose[1] - self.bunker_pose[1]
        direct = (self.bunker_pose[3] if math.hypot(dx, dy) <= 1e-6
                  else math.atan2(dy, dx))
        headings = (direct, self.brick_pose[3],
                    self.brick_pose[3] + math.pi,
                    self.brick_pose[3] + math.pi / 2.0,
                    self.brick_pose[3] - math.pi / 2.0)
        accepted = []
        candidates = []
        for heading in headings:
            heading = _normalize_angle(heading)
            if any(abs(_normalize_angle(heading - prior)) <= 1e-6
                   for prior in accepted):
                continue
            accepted.append(heading)
            candidates.append((
                self.brick_pose[0] - math.cos(heading) * 0.82,
                self.brick_pose[1] - math.sin(heading) * 0.82,
                heading))
        return tuple(candidates)

    def direct_approach_is_blocked(self):
        """Require the laser-marked wall to intersect the padded footprint."""
        if self.occluder is None:
            return False
        direct = self._frozen_candidates()[0]
        wall_pose = (self.occluder.pose[0], self.occluder.pose[1],
                     self.occluder.pose[3])
        # Exact frozen 1.00 x 0.74 m footprint plus its 0.02 m padding.
        # A separate scenario contract guarantees that the wall crosses the
        # navigation laser plane and is therefore marked by ObstacleLayer.
        return _oriented_rectangles_intersect(
            direct, (1.04, 0.78), wall_pose, self.occluder.size[:2])

    def has_clear_supported_grasp_approach(self):
        """Admit a frozen candidate with clear base and arm corridors."""
        if self.occluder is None:
            return True
        wall_pose = (self.occluder.pose[0], self.occluder.pose[1],
                     self.occluder.pose[3])
        expanded_wall = (self.occluder.size[0] + 0.16,
                         self.occluder.size[1] + 0.16, 1e6)
        for candidate in self._frozen_candidates()[1:]:
            bearing = abs(_normalize_angle(math.atan2(
                candidate[1] - self.bunker_pose[1],
                candidate[0] - self.bunker_pose[0]) -
                self.bunker_pose[3]))
            if not (bearing <= math.radians(30.0) or
                    bearing >= math.radians(100.0)):
                continue
            if _oriented_rectangles_intersect(
                    candidate, (1.08, 0.82), wall_pose,
                    self.occluder.size[:2]):
                continue
            arm_start = (
                candidate[0] + math.cos(candidate[2]) * 0.15,
                candidate[1] + math.sin(candidate[2]) * 0.15,
                0.20)
            brick = (self.brick_pose[0], self.brick_pose[1], 0.20)
            if not _segment_intersects_box(
                    arm_start, brick, self.occluder.pose, expanded_wall):
                return True
        return False


@dataclass(frozen=True)
class BenchmarkMatrix:
    expected_count: int
    strategies: tuple
    scenarios: tuple

    def as_document(self):
        return {
            "expected_count": self.expected_count,
            "strategies": list(self.strategies),
            "scenarios": [item.as_document() for item in self.scenarios],
        }


def _occluder(document, difficulty):
    if document is None:
        if difficulty != "Easy":
            raise ScenarioError("Medium/Hard scenarios require an occluder")
        return None
    if difficulty == "Easy" or not isinstance(document, dict) or set(document) != {
            "model", "pose", "size"}:
        raise ScenarioError("occluder schema is invalid")
    model = str(document["model"])
    expected = "{}_occluder".format(difficulty.lower())
    if model != expected:
        raise ScenarioError("occluder model does not match difficulty")
    pose = _finite_vector(document["pose"], 4, "occluder pose")
    size = _finite_vector(document["size"], 3, "occluder size")
    if any(value <= 0.0 for value in size) or pose[2] <= 0.0:
        raise ScenarioError("occluder dimensions and height must be positive")
    return Occluder(model, pose, size)


def _scenario(document):
    required = {
        "id", "difficulty", "bunker_pose", "brick_pose", "p450_initial",
        "viewpoint_world_pose", "viewpoint_command_pose", "occluder",
    }
    if not isinstance(document, dict) or set(document) != required:
        raise ScenarioError("scenario schema is invalid")
    scenario_id = str(document["id"])
    difficulty = str(document["difficulty"])
    if not scenario_id or difficulty not in ("Easy", "Medium", "Hard"):
        raise ScenarioError("scenario id/difficulty is invalid")
    result = BenchmarkScenario(
        scenario_id=scenario_id,
        difficulty=difficulty,
        bunker_pose=_finite_vector(document["bunker_pose"], 4, "bunker pose"),
        brick_pose=_finite_vector(document["brick_pose"], 4, "brick pose"),
        p450_initial=_finite_vector(document["p450_initial"], 4, "P450 pose"),
        viewpoint_world_pose=_finite_vector(
            document["viewpoint_world_pose"], 4, "viewpoint world pose"),
        viewpoint_command_pose=_finite_vector(
            document["viewpoint_command_pose"], 4, "viewpoint command pose"),
        occluder=_occluder(document["occluder"], difficulty),
    )
    if not result.initial_geometry_clear():
        raise ScenarioError("initial geometry intersects: {}".format(scenario_id))
    if not result.p450_visibility_clear():
        raise ScenarioError("P450 view is occluded: {}".format(scenario_id))
    if not result.has_nominal_safe_approach():
        raise ScenarioError("no nominal safe approach: {}".format(scenario_id))
    return result


def load_benchmark_scenario(source):
    """Load one renderer-produced scenario without weakening its schema."""
    if isinstance(source, (str, pathlib.Path)):
        try:
            document = yaml.safe_load(pathlib.Path(source).read_text(
                encoding="utf-8"))
        except (OSError, yaml.YAMLError) as error:
            raise ScenarioError("cannot read benchmark scenario: {}".format(
                error))
    else:
        document = source
    return _scenario(document)


def load_benchmark_matrix(source):
    if isinstance(source, (str, pathlib.Path)):
        try:
            document = yaml.safe_load(pathlib.Path(source).read_text(
                encoding="utf-8"))
        except (OSError, yaml.YAMLError) as error:
            raise ScenarioError("cannot read benchmark matrix: {}".format(error))
    else:
        document = source
    if not isinstance(document, dict) or set(document) != {
            "expected_count", "strategies", "scenarios"}:
        raise ScenarioError("matrix schema is invalid")
    if int(document["expected_count"]) != 15:
        raise ScenarioError("benchmark requires exactly 15 scenarios")
    if document["strategies"] != ["ground", "aerial"]:
        raise ScenarioError("strategies must be ground then aerial")
    scenarios = tuple(_scenario(item) for item in document["scenarios"])
    if len(scenarios) != 15:
        raise ScenarioError("benchmark requires exactly 15 scenarios")
    identifiers = [item.scenario_id for item in scenarios]
    if len(set(identifiers)) != len(identifiers):
        raise ScenarioError("scenario identifiers must be unique")
    counts = {tier: sum(item.difficulty == tier for item in scenarios)
              for tier in ("Easy", "Medium", "Hard")}
    if counts != {"Easy": 5, "Medium": 5, "Hard": 5}:
        raise ScenarioError("benchmark requires five scenarios per tier")
    return BenchmarkMatrix(15, ("ground", "aerial"), scenarios)


def canonical_scenario_hash(scenario):
    encoded = json.dumps(
        scenario.as_document(), sort_keys=True,
        separators=(",", ":"), allow_nan=False).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest()


def strategy_trial_order(matrix):
    return tuple((scenario, strategy)
                 for scenario in matrix.scenarios
                 for strategy in matrix.strategies)
