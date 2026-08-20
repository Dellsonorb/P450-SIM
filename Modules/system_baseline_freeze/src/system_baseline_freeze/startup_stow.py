"""Pure validation primitives for the physical AUBO startup stow."""
import math


def validate_initial_joint_positions(expected, observed, tolerance):
    """Validate a paused entity's complete spawn-time joint configuration."""
    if (not isinstance(expected, dict) or not isinstance(observed, dict) or
            set(expected) != set(observed) or not expected):
        raise ValueError("initial joint set mismatch")
    tolerance = float(tolerance)
    if not math.isfinite(tolerance) or tolerance <= 0.0:
        raise ValueError("initial joint tolerance must be finite and positive")
    names = sorted(expected)
    try:
        expected_values = [float(expected[name]) for name in names]
        observed_values = [float(observed[name]) for name in names]
    except (TypeError, ValueError):
        raise ValueError("initial joint positions must be numeric")
    if not all(math.isfinite(value)
               for value in expected_values + observed_values):
        raise ValueError("initial joint positions must be finite")
    errors = [abs(actual - target) for actual, target in
              zip(observed_values, expected_values)]
    maximum_error = max(errors)
    if maximum_error > tolerance:
        raise ValueError("initial joint position error exceeds tolerance")
    return {
        "joint_names": names,
        "expected_positions": expected_values,
        "observed_positions": observed_values,
        "maximum_error": maximum_error,
        "tolerance": tolerance,
    }


def bounded_motion_duration(current, target, max_speed, min_duration,
                            max_duration):
    """Return a conservative point-to-point duration or reject unsafe input."""
    values = [current, target, max_speed, min_duration, max_duration]
    try:
        values = [float(value) for value in values]
    except (TypeError, ValueError):
        raise ValueError("motion duration inputs must be finite numbers")
    current, target, max_speed, min_duration, max_duration = values
    if (not all(math.isfinite(value) for value in values) or
            max_speed <= 0.0 or min_duration <= 0.0 or
            max_duration <= 0.0 or min_duration > max_duration):
        raise ValueError("invalid bounded motion duration contract")
    duration = max(min_duration, abs(target - current) / max_speed)
    if duration > max_duration:
        raise ValueError("required motion exceeds maximum safe duration")
    return duration


def validate_gripper_preopen_start(position, lower, upper, target,
                                   numerical_tolerance):
    """Fail closed unless the first FJT starts inside real AG95 limits."""
    try:
        position, lower, upper, target, numerical_tolerance = [
            float(value) for value in (
                position, lower, upper, target, numerical_tolerance)]
    except (TypeError, ValueError):
        raise ValueError("gripper preopen values must be finite numbers")
    if (not all(math.isfinite(value)
                for value in (position, lower, upper, target,
                              numerical_tolerance)) or
            lower >= upper or numerical_tolerance < 0.0):
        raise ValueError("invalid gripper joint limits")
    if not lower - numerical_tolerance <= position <= upper + numerical_tolerance:
        raise ValueError("gripper initial position outside hardware limits")
    if not lower <= target <= upper:
        raise ValueError("gripper target outside hardware limits")
    command_initial = min(max(position, lower), upper)
    return {
        "initial_position": position,
        "command_initial_position": command_initial,
        "target": target,
        "joint_limits": [lower, upper],
        "numerical_tolerance": numerical_tolerance,
        "numerical_clamp": abs(command_initial - position),
        "nearest_limit_margin": max(
            0.0, min(position - lower, upper - position)),
    }


def merge_allowed_collision_pairs(entry_names, entry_values, allowed_pairs):
    """Add only named compatibility pairs to a complete square ACM."""
    names = list(entry_names)
    values = [list(row) for row in entry_values]
    if (len(names) != len(set(names)) or len(values) != len(names) or
            any(len(row) != len(names) for row in values)):
        raise ValueError("allowed collision matrix must be square and unique")
    normalized = []
    for left, right in allowed_pairs:
        if not left or not right or left == right:
            raise ValueError("allowed collision pair must name two links")
        normalized.append((str(left), str(right)))
        for name in (left, right):
            if name in names:
                continue
            names.append(name)
            for row in values:
                row.append(False)
            values.append([False] * len(names))
    changed = 0
    for left, right in normalized:
        left_index = names.index(left)
        right_index = names.index(right)
        if not values[left_index][right_index]:
            changed += 1
        values[left_index][right_index] = True
        values[right_index][left_index] = True
    return names, values, changed


def _trajectory_from_plan(plan):
    if isinstance(plan, tuple):
        if len(plan) < 2 or not bool(plan[0]):
            return None
        plan = plan[1]
    return getattr(plan, "joint_trajectory", plan)


def validate_planned_trajectory(plan, joint_names, target,
                                endpoint_tolerance):
    """Fail closed unless a MoveIt plan exactly satisfies the joint target."""
    trajectory = _trajectory_from_plan(plan)
    points = getattr(trajectory, "points", None)
    if trajectory is None or not points:
        return None, "PLANNED_TRAJECTORY_EMPTY", None
    names = list(getattr(trajectory, "joint_names", []))
    endpoint = list(getattr(points[-1], "positions", []))
    required = list(joint_names)
    if (len(names) != len(set(names)) or len(endpoint) != len(names) or
            set(names) != set(required) or len(target) != len(required)):
        return None, "PLANNED_JOINT_CONTRACT_INVALID", None
    values = dict(zip(names, endpoint))
    errors = [abs(float(values[name]) - float(value))
              for name, value in zip(required, target)]
    if not all(math.isfinite(value) for value in errors):
        return None, "PLANNED_ENDPOINT_NONFINITE", None
    if max(errors) > float(endpoint_tolerance):
        return None, "PLANNED_ENDPOINT_ERROR", None
    duration = float(points[-1].time_from_start.to_sec())
    if not math.isfinite(duration) or duration <= 0.0:
        return None, "PLANNED_DURATION_INVALID", None
    return trajectory, None, duration


class PositionSpanSettleWindow:
    """Latch when fresh positions stay inside a bounded continuous window."""
    def __init__(self, joint_names, position_span_tolerance, stable_duration,
                 max_sample_age):
        self.joint_names = list(joint_names)
        self.position_span_tolerance = float(position_span_tolerance)
        self.stable_duration_required = float(stable_duration)
        self.max_sample_age = float(max_sample_age)
        self.reset()

    def reset(self):
        self.samples = []
        self.stable_elapsed = 0.0
        self.max_span = None
        self.last_stamp = None
        self.sample_count = 0

    def _reject(self):
        self.samples = []
        self.stable_elapsed = 0.0
        return False

    def observe(self, now, stamp, names, positions):
        try:
            now = float(now); stamp = float(stamp)
            if (not math.isfinite(now) or not math.isfinite(stamp) or
                    stamp <= 0.0 or now < stamp or
                    now - stamp > self.max_sample_age or
                    (self.last_stamp is not None and
                     stamp <= self.last_stamp) or
                    len(names) != len(positions)):
                return self._reject()
            by_position = dict(zip(names, positions))
            if not all(name in by_position for name in self.joint_names):
                return self._reject()
            values = [float(by_position[name]) for name in self.joint_names]
            if not all(math.isfinite(value) for value in values):
                return self._reject()
        except (TypeError, ValueError):
            return self._reject()
        self.last_stamp = stamp
        self.sample_count += 1
        self.samples.append((stamp, values))
        spans = [max(sample[1][index] for sample in self.samples) -
                 min(sample[1][index] for sample in self.samples)
                 for index in range(len(self.joint_names))]
        self.max_span = max(spans)
        if self.max_span > self.position_span_tolerance:
            self.samples = [(stamp, values)]
            self.stable_elapsed = 0.0
            return False
        cutoff = stamp - self.stable_duration_required
        while len(self.samples) > 1 and self.samples[1][0] <= cutoff:
            self.samples.pop(0)
        self.stable_elapsed = stamp - self.samples[0][0]
        return self.stable_elapsed >= self.stable_duration_required


class JointSettleWindow:
    """Require fresh, increasing joint samples stable for a full window."""
    def __init__(self, joint_names, target, position_tolerance,
                 velocity_tolerance, stable_duration, max_sample_age):
        self.joint_names = list(joint_names)
        self.target = dict(zip(self.joint_names, target))
        self.position_tolerance = float(position_tolerance)
        self.velocity_tolerance = float(velocity_tolerance)
        self.stable_duration_required = float(stable_duration)
        self.max_sample_age = float(max_sample_age)
        self.reset()

    def reset(self):
        self.stable_since = None
        self.stable_elapsed = 0.0
        self.max_error = None
        self.max_velocity = None
        self.last_stamp = None
        self.sample_count = 0
        self.last_error_by_joint = {}
        self.last_velocity_by_joint = {}
        self.peak_error_by_joint = {name: 0.0 for name in self.joint_names}
        self.peak_velocity_by_joint = {
            name: 0.0 for name in self.joint_names}
        self.last_rejection_reason = None
        self.last_rejection_joint = None
        self.rejection_counts = {
            "SAMPLE_INVALID": 0,
            "POSITION_LIMIT": 0,
            "VELOCITY_LIMIT": 0,
        }
        self.rejection_counts_by_joint = {
            reason: {name: 0 for name in self.joint_names}
            for reason in ("POSITION_LIMIT", "VELOCITY_LIMIT")
        }

    def _reject(self, reason="SAMPLE_INVALID", joint=None):
        self.stable_since = None
        self.stable_elapsed = 0.0
        self.last_rejection_reason = reason
        self.last_rejection_joint = joint
        self.rejection_counts[reason] = self.rejection_counts.get(reason, 0) + 1
        if reason in self.rejection_counts_by_joint and joint is not None:
            per_joint = self.rejection_counts_by_joint[reason]
            per_joint[joint] = per_joint.get(joint, 0) + 1
        return False

    def observe(self, now, stamp, names, positions, velocities):
        try:
            now = float(now); stamp = float(stamp)
            if (not math.isfinite(now) or not math.isfinite(stamp) or
                    stamp <= 0.0 or now < stamp or
                    now - stamp > self.max_sample_age or
                    (self.last_stamp is not None and stamp <= self.last_stamp) or
                    len(names) != len(positions) or
                    len(names) != len(velocities)):
                return self._reject()
            by_position = dict(zip(names, positions))
            by_velocity = dict(zip(names, velocities))
            if not all(name in by_position and name in by_velocity
                       for name in self.joint_names):
                return self._reject()
            errors = [abs(float(by_position[name]) - self.target[name])
                      for name in self.joint_names]
            speeds = [abs(float(by_velocity[name]))
                      for name in self.joint_names]
            if not all(math.isfinite(value) for value in errors + speeds):
                return self._reject()
        except (TypeError, ValueError):
            return self._reject()
        self.last_stamp = stamp
        self.max_error = max(errors)
        self.max_velocity = max(speeds)
        self.last_error_by_joint = dict(zip(self.joint_names, errors))
        self.last_velocity_by_joint = dict(zip(self.joint_names, speeds))
        for name in self.joint_names:
            self.peak_error_by_joint[name] = max(
                self.peak_error_by_joint[name],
                self.last_error_by_joint[name])
            self.peak_velocity_by_joint[name] = max(
                self.peak_velocity_by_joint[name],
                self.last_velocity_by_joint[name])
        self.sample_count += 1
        if self.max_error > self.position_tolerance:
            joint = max(self.joint_names,
                        key=self.last_error_by_joint.__getitem__)
            return self._reject("POSITION_LIMIT", joint)
        if self.max_velocity > self.velocity_tolerance:
            joint = max(self.joint_names,
                        key=self.last_velocity_by_joint.__getitem__)
            return self._reject("VELOCITY_LIMIT", joint)
        if self.stable_since is None:
            self.stable_since = stamp
            self.stable_elapsed = 0.0
            return False
        self.stable_elapsed = stamp - self.stable_since
        return self.stable_elapsed >= self.stable_duration_required
