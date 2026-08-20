"""Fail-closed controller-settle gate for the Noetic compatibility wrapper."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class StabilityResult:
    state: str
    max_error: object = None
    max_velocity: object = None


class ControllerStabilityGate:
    def __init__(self, joint_names, targets, minimum_delay,
                 stable_duration, position_tolerance, velocity_tolerance,
                 sample_max_age):
        self.joint_names = tuple(joint_names)
        self.targets = tuple(float(value) for value in targets)
        values = (minimum_delay, stable_duration, position_tolerance,
                  velocity_tolerance, sample_max_age)
        if (not self.joint_names or len(self.joint_names) != len(self.targets)
                or len(set(self.joint_names)) != len(self.joint_names)
                or not all(math.isfinite(float(value)) and float(value) >= 0.0
                           for value in values)
                or not all(math.isfinite(value) for value in self.targets)):
            raise ValueError("invalid controller stability configuration")
        self.minimum_delay = float(minimum_delay)
        self.stable_duration = float(stable_duration)
        self.position_tolerance = float(position_tolerance)
        self.velocity_tolerance = float(velocity_tolerance)
        self.sample_max_age = float(sample_max_age)
        self.armed_at = None
        self.stable_since = None
        self.forwarded = False

    def arm(self, now):
        now = float(now)
        if not math.isfinite(now):
            raise ValueError("arm time is invalid")
        self.armed_at = now
        self.stable_since = None
        self.forwarded = False

    def _unstable(self, state, error=None, velocity=None):
        self.stable_since = None
        return StabilityResult(state, error, velocity)

    def evaluate(self, now, sample_time, positions, velocities):
        if self.forwarded:
            return StabilityResult("FORWARDED")
        if self.armed_at is None:
            return StabilityResult("DISARMED")
        now, sample_time = float(now), float(sample_time)
        if not math.isfinite(now) or not math.isfinite(sample_time):
            return self._unstable("INVALID_SAMPLE")
        if now < self.armed_at:
            return self._unstable("INVALID_TIME")
        if now - self.armed_at < self.minimum_delay:
            return self._unstable("WAITING_DELAY")
        if sample_time > now or now - sample_time > self.sample_max_age:
            return self._unstable("STALE_SAMPLE")
        if any(name not in positions or name not in velocities
               for name in self.joint_names):
            return self._unstable("MISSING_JOINT")
        values = [(float(positions[name]), float(velocities[name]))
                  for name in self.joint_names]
        if not all(math.isfinite(position) and math.isfinite(velocity)
                   for position, velocity in values):
            return self._unstable("INVALID_SAMPLE")
        maximum_error = max(abs(values[index][0] - self.targets[index])
                            for index in range(len(values)))
        maximum_velocity = max(abs(value[1]) for value in values)
        if maximum_error > self.position_tolerance:
            return self._unstable(
                "OUT_OF_POSITION", maximum_error, maximum_velocity)
        if maximum_velocity > self.velocity_tolerance:
            return self._unstable("MOVING", maximum_error, maximum_velocity)
        if self.stable_since is None:
            self.stable_since = now
        if now - self.stable_since < self.stable_duration:
            return StabilityResult(
                "STABILIZING", maximum_error, maximum_velocity)
        return StabilityResult("READY", maximum_error, maximum_velocity)

    def mark_forwarded(self):
        self.forwarded = True
