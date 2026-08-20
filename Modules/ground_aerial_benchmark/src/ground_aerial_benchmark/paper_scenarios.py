"""Strict O/T-decoupled scenarios for the M3.1 paper benchmark."""

from collections import Counter
from dataclasses import dataclass
import hashlib
import json
import math
import pathlib

import yaml

from ground_aerial_benchmark.scenarios import (
    ScenarioError,
    _finite_vector,
    _normalize_angle,
    _oriented_rectangles_intersect,
    _point_inside_box_xy,
    _segment_intersects_box,
)


CONDITIONS = ("O0T0", "O1T0", "O0T1", "O1T1")
CONDITION_COUNTS = {"O0T0": 4, "O1T0": 6, "O0T1": 4, "O1T1": 4}


class PaperScenarioError(ScenarioError):
    pass


@dataclass(frozen=True)
class PaperObstacle:
    model: str
    role: str
    pose: tuple
    size: tuple

    def as_document(self):
        return {
            "model": self.model,
            "role": self.role,
            "pose": list(self.pose),
            "size": list(self.size),
        }


@dataclass(frozen=True)
class PaperScenario:
    scenario_id: str
    condition: str
    bunker_pose: tuple
    brick_pose: tuple
    p450_initial: tuple
    viewpoint_world_pose: tuple
    viewpoint_command_pose: tuple
    ground_view_origin: tuple
    obstacles: tuple

    @property
    def difficulty(self):
        """Compatibility label consumed by the unchanged trial result path."""
        return self.condition

    def as_document(self):
        return {
            "id": self.scenario_id,
            "condition": self.condition,
            "bunker_pose": list(self.bunker_pose),
            "brick_pose": list(self.brick_pose),
            "p450_initial": list(self.p450_initial),
            "viewpoint_world_pose": list(self.viewpoint_world_pose),
            "viewpoint_command_pose": list(self.viewpoint_command_pose),
            "ground_view_origin": list(self.ground_view_origin),
            "obstacles": [item.as_document() for item in self.obstacles],
        }

    def _obstacles(self, role=None):
        return tuple(item for item in self.obstacles
                     if role is None or item.role == role)

    def p450_visibility_clear(self):
        camera = self.viewpoint_world_pose[:3]
        brick = self.brick_pose[:3]
        return not any(_segment_intersects_box(
            camera, brick, item.pose, item.size) for item in self.obstacles)

    def ground_view_occluded(self):
        brick_top = (self.brick_pose[0], self.brick_pose[1],
                     self.brick_pose[2] + 0.055)
        return any(_segment_intersects_box(
            self.ground_view_origin, brick_top, item.pose, item.size)
                   for item in self._obstacles("occlusion"))

    def initial_geometry_clear(self):
        bunker = (self.bunker_pose[0], self.bunker_pose[1],
                  self.bunker_pose[3])
        for item in self.obstacles:
            obstacle = (item.pose[0], item.pose[1], item.pose[3])
            if _oriented_rectangles_intersect(
                    bunker, (1.04, 0.78), obstacle, item.size[:2]):
                return False
            if _point_inside_box_xy(
                    self.brick_pose[:2], item.pose, item.size, 0.115):
                return False
            if _point_inside_box_xy(
                    self.p450_initial[:2], item.pose, item.size, 0.50):
                return False
        return True

    def initial_planar_clearance(self, obstacle):
        """Conservative BUNKER-to-obstacle XY clearance at trial start."""
        bunker_yaw = self.bunker_pose[3]
        dx = obstacle.pose[0] - self.bunker_pose[0]
        dy = obstacle.pose[1] - self.bunker_pose[1]
        cosine = math.cos(bunker_yaw)
        sine = math.sin(bunker_yaw)
        local_x = cosine * dx + sine * dy
        local_y = -sine * dx + cosine * dy
        relative = obstacle.pose[3] - bunker_yaw
        relative_cosine = abs(math.cos(relative))
        relative_sine = abs(math.sin(relative))
        obstacle_extent_x = (
            relative_cosine * obstacle.size[0] * 0.5 +
            relative_sine * obstacle.size[1] * 0.5)
        obstacle_extent_y = (
            relative_sine * obstacle.size[0] * 0.5 +
            relative_cosine * obstacle.size[1] * 0.5)
        gap_x = max(0.0, abs(local_x) - (0.52 + obstacle_extent_x))
        gap_y = max(0.0, abs(local_y) - (0.39 + obstacle_extent_y))
        return math.hypot(gap_x, gap_y)

    def frozen_candidates(self):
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
                heading,
            ))
        return tuple(candidates)

    def _candidate_pose_and_arm_clear(self, candidate):
        # Perception screens are removed and the costmap is audited clear
        # before the common downstream starts.  Only traversal geometry is
        # relevant to the frozen Approach/Navigation contract.
        for item in self._obstacles("traversal"):
            obstacle = (item.pose[0], item.pose[1], item.pose[3])
            if _oriented_rectangles_intersect(
                    candidate, (1.04, 0.78), obstacle, item.size[:2]):
                return False
            arm_start = (candidate[0] + math.cos(candidate[2]) * 0.15,
                         candidate[1] + math.sin(candidate[2]) * 0.15,
                         0.20)
            arm_box = (item.size[0] + 0.16,
                       item.size[1] + 0.16, 10.0)
            if _segment_intersects_box(
                    arm_start,
                    (self.brick_pose[0], self.brick_pose[1], 0.20),
                    item.pose, arm_box):
                return False
        return True

    def _route_segment_clear(self, start, end):
        return not any(_segment_intersects_box(
            (start[0], start[1], 0.40), (end[0], end[1], 0.40),
            item.pose,
            (item.size[0] + 1.04, item.size[1] + 0.78, 10.0))
                       for item in self._obstacles("traversal"))

    def _route_clear(self, candidate):
        start = self.bunker_pose[:2]
        end = candidate[:2]
        if self._route_segment_clear(start, end):
            return True
        # A one-corner visibility detour is sufficient for the isolated box
        # geometry admitted by this benchmark.  This is only a conservative
        # scene contract; move_base remains the sole runtime planner.
        for item in self._obstacles("traversal"):
            half_x = (item.size[0] + 1.04) * 0.5 + 0.10
            half_y = (item.size[1] + 0.78) * 0.5 + 0.10
            cosine = math.cos(item.pose[3])
            sine = math.sin(item.pose[3])
            for local_x, local_y in ((half_x, half_y),
                                     (half_x, -half_y),
                                     (-half_x, half_y),
                                     (-half_x, -half_y)):
                waypoint = (
                    item.pose[0] + cosine * local_x - sine * local_y,
                    item.pose[1] + sine * local_x + cosine * local_y,
                )
                if (self._route_segment_clear(start, waypoint) and
                        self._route_segment_clear(waypoint, end)):
                    return True
        return False

    def has_clear_frozen_route(self):
        return any(self._candidate_pose_and_arm_clear(candidate) and
                   self._route_clear(candidate)
                   for candidate in self.frozen_candidates())

    def nominal_route_restricted(self):
        direct = self.frozen_candidates()[0]
        for item in self._obstacles("traversal"):
            obstacle = (item.pose[0], item.pose[1], item.pose[3])
            if _oriented_rectangles_intersect(
                    direct, (1.04, 0.78), obstacle, item.size[:2]):
                return True
            # Frozen global/local costmaps use a 0.15 m InflationLayer around
            # the 0.02 m padded footprint.  Include both sides of that exact
            # radius when classifying a nominal corridor as restricted.
            route_box = (item.size[0] + 1.04 + 0.30,
                         item.size[1] + 0.78 + 0.30, 10.0)
            if _segment_intersects_box(
                    (self.bunker_pose[0], self.bunker_pose[1], 0.40),
                    (direct[0], direct[1], 0.40), item.pose, route_box):
                return True
        return False


@dataclass(frozen=True)
class PaperMatrix:
    expected_count: int
    strategies: tuple
    scenarios: tuple

    def as_document(self):
        return {
            "expected_count": self.expected_count,
            "strategies": list(self.strategies),
            "scenarios": [item.as_document() for item in self.scenarios],
        }


def _obstacle(document):
    if not isinstance(document, dict) or set(document) != {
            "model", "role", "pose", "size"}:
        raise PaperScenarioError("paper obstacle schema is invalid")
    model = str(document["model"])
    role = str(document["role"])
    if not model or role not in ("occlusion", "traversal"):
        raise PaperScenarioError("paper obstacle identity is invalid")
    pose = _finite_vector(document["pose"], 4, "paper obstacle pose")
    size = _finite_vector(document["size"], 3, "paper obstacle size")
    if any(value <= 0.0 for value in size) or pose[2] <= 0.0:
        raise PaperScenarioError("paper obstacle geometry must be positive")
    return PaperObstacle(model, role, pose, size)


def _scenario(document):
    required = {
        "id", "condition", "bunker_pose", "brick_pose", "p450_initial",
        "viewpoint_world_pose", "viewpoint_command_pose",
        "ground_view_origin", "obstacles",
    }
    if not isinstance(document, dict) or set(document) != required:
        raise PaperScenarioError("paper scenario schema is invalid")
    scenario_id = str(document["id"])
    condition = str(document["condition"])
    if not scenario_id or condition not in CONDITIONS:
        raise PaperScenarioError("paper scenario id/condition is invalid")
    obstacles = tuple(_obstacle(item) for item in document["obstacles"])
    models = [item.model for item in obstacles]
    if len(models) != len(set(models)):
        raise PaperScenarioError("paper obstacle model names must be unique")
    roles = Counter(item.role for item in obstacles)
    expected = {
        "occlusion": int(condition.startswith("O1")),
        "traversal": int(condition.endswith("T1")),
    }
    if any(roles[role] != count for role, count in expected.items()):
        raise PaperScenarioError("paper obstacle roles do not match condition")
    result = PaperScenario(
        scenario_id=scenario_id,
        condition=condition,
        bunker_pose=_finite_vector(document["bunker_pose"], 4, "bunker pose"),
        brick_pose=_finite_vector(document["brick_pose"], 4, "brick pose"),
        p450_initial=_finite_vector(document["p450_initial"], 4, "P450 pose"),
        viewpoint_world_pose=_finite_vector(
            document["viewpoint_world_pose"], 4, "viewpoint world pose"),
        viewpoint_command_pose=_finite_vector(
            document["viewpoint_command_pose"], 4, "viewpoint command pose"),
        ground_view_origin=_finite_vector(
            document["ground_view_origin"], 3, "Ground view origin"),
        obstacles=obstacles,
    )
    if not result.initial_geometry_clear():
        raise PaperScenarioError("paper initial geometry intersects: {}".format(
            scenario_id))
    if any(result.initial_planar_clearance(item) < 0.08
           for item in result._obstacles("traversal")):
        raise PaperScenarioError(
            "paper traversal obstacle lacks initial clearance: {}".format(
                scenario_id))
    if not result.p450_visibility_clear():
        raise PaperScenarioError("paper P450 view is occluded: {}".format(
            scenario_id))
    if result.ground_view_occluded() != condition.startswith("O1"):
        raise PaperScenarioError("paper Ground occlusion label mismatch: {}".format(
            scenario_id))
    if condition.endswith("T0") and not result.has_clear_frozen_route():
        raise PaperScenarioError("paper T0 has no clear frozen route: {}".format(
            scenario_id))
    if condition.endswith("T1") and not result.nominal_route_restricted():
        raise PaperScenarioError("paper T1 does not restrict nominal route: {}".format(
            scenario_id))
    return result


def load_paper_scenario(source):
    if isinstance(source, (str, pathlib.Path)):
        try:
            document = yaml.safe_load(pathlib.Path(source).read_text(
                encoding="utf-8"))
        except (OSError, yaml.YAMLError) as error:
            raise PaperScenarioError(
                "cannot read paper scenario: {}".format(error))
    else:
        document = source
    return _scenario(document)


def load_paper_matrix(source):
    if isinstance(source, (str, pathlib.Path)):
        try:
            document = yaml.safe_load(pathlib.Path(source).read_text(
                encoding="utf-8"))
        except (OSError, yaml.YAMLError) as error:
            raise PaperScenarioError("cannot read paper matrix: {}".format(error))
    else:
        document = source
    if not isinstance(document, dict) or set(document) != {
            "expected_count", "strategies", "scenarios"}:
        raise PaperScenarioError("paper matrix schema is invalid")
    if int(document["expected_count"]) != 18:
        raise PaperScenarioError("paper benchmark requires exactly 18 scenarios")
    if document["strategies"] != ["ground", "aerial"]:
        raise PaperScenarioError("paper strategies must be ground then aerial")
    scenarios = tuple(_scenario(item) for item in document["scenarios"])
    if len(scenarios) != 18:
        raise PaperScenarioError("paper benchmark requires exactly 18 scenarios")
    identifiers = [item.scenario_id for item in scenarios]
    if len(identifiers) != len(set(identifiers)):
        raise PaperScenarioError("paper scenario identifiers must be unique")
    counts = Counter(item.condition for item in scenarios)
    if dict(counts) != CONDITION_COUNTS:
        raise PaperScenarioError("paper benchmark requires 4/6/4/4 conditions")
    return PaperMatrix(18, ("ground", "aerial"), scenarios)


def canonical_paper_scenario_hash(scenario):
    encoded = json.dumps(
        scenario.as_document(), sort_keys=True, separators=(",", ":"),
        allow_nan=False).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest()


def paper_strategy_trial_order(matrix):
    return tuple((scenario, strategy)
                 for scenario in matrix.scenarios
                 for strategy in matrix.strategies)
