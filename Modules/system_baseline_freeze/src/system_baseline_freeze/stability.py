"""Pure side-up Brick stability protocol; this module never writes state."""

from dataclasses import asdict, dataclass
import math


def _angle_error(first, second):
    return abs((float(first) - float(second) + math.pi) %
               (2.0 * math.pi) - math.pi)


@dataclass(frozen=True)
class BrickObservation:
    stamp: float
    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float
    linear_speed: float
    angular_speed: float


@dataclass(frozen=True)
class BrickStabilityConfig:
    expected_x: float
    expected_y: float
    expected_z: float
    expected_yaw: float
    max_xy_error: float
    max_height_error: float
    max_tilt: float
    max_yaw_error: float
    max_linear_speed: float
    max_angular_speed: float
    settle_duration: float
    max_update_age: float

    def __post_init__(self):
        values = asdict(self)
        if not all(math.isfinite(float(value)) for value in values.values()):
            raise ValueError("stability configuration must be finite")
        positive = (
            self.max_xy_error, self.max_height_error, self.max_tilt,
            self.max_yaw_error, self.max_linear_speed,
            self.max_angular_speed, self.settle_duration,
            self.max_update_age,
        )
        if any(value <= 0.0 for value in positive):
            raise ValueError("stability limits must be positive")


@dataclass(frozen=True)
class BrickStabilityResult:
    state: str
    reason: str
    audit: dict


class BrickStabilityGate:
    def __init__(self, config):
        if not isinstance(config, BrickStabilityConfig):
            raise TypeError("config must be BrickStabilityConfig")
        self.config = config
        self.state = "WAITING"
        self.reason = "NO_OBSERVATION"
        self.stable_since = None
        self.last_observation = None
        self.t0_ros_time = None

    def _audit(self, observation=None, now=None):
        audit = {
            "state": self.state,
            "reason": self.reason,
            "stable_since": self.stable_since,
            "stable_duration": 0.0,
            "t0_ros_time": self.t0_ros_time,
        }
        if now is not None and self.stable_since is not None:
            audit["stable_duration"] = max(0.0, float(now) - self.stable_since)
        if observation is not None:
            audit.update({
                "stamp": float(observation.stamp),
                "position": [float(observation.x), float(observation.y),
                             float(observation.z)],
                "rpy": [float(observation.roll), float(observation.pitch),
                        float(observation.yaw)],
                "linear_speed": float(observation.linear_speed),
                "angular_speed": float(observation.angular_speed),
                "xy_error": math.hypot(
                    float(observation.x) - self.config.expected_x,
                    float(observation.y) - self.config.expected_y),
                "height_error": abs(
                    float(observation.z) - self.config.expected_z),
                "tilt": max(abs(float(observation.roll)),
                            abs(float(observation.pitch))),
                "yaw_error": _angle_error(
                    observation.yaw, self.config.expected_yaw),
            })
        return audit

    def _result(self, observation=None, now=None):
        audit = self._audit(observation, now)
        audit["state"] = self.state
        audit["reason"] = self.reason
        return BrickStabilityResult(self.state, self.reason, audit)

    def _fail_or_wait(self, reason, observation, now):
        self.stable_since = None
        if self.state == "READY":
            self.state = "FAILED"
        else:
            self.state = "WAITING"
        self.reason = reason
        return self._result(observation, now)

    def _validation_reason(self, observation, now):
        values = tuple(float(value) for value in asdict(observation).values()) + (
            float(now),)
        if not all(math.isfinite(value) for value in values):
            return "NONFINITE"
        if observation.stamp > now + self.config.max_update_age or \
                now - observation.stamp > self.config.max_update_age:
            return "MODEL_STATE_STALE"
        if max(abs(observation.roll), abs(observation.pitch)) > \
                self.config.max_tilt:
            return "TILT"
        if math.hypot(observation.x - self.config.expected_x,
                      observation.y - self.config.expected_y) > \
                self.config.max_xy_error:
            return "XY_POSITION"
        if abs(observation.z - self.config.expected_z) > \
                self.config.max_height_error:
            return "CENTER_HEIGHT"
        if _angle_error(observation.yaw, self.config.expected_yaw) > \
                self.config.max_yaw_error:
            return "YAW"
        if observation.linear_speed > self.config.max_linear_speed:
            return "LINEAR_SPEED"
        if observation.angular_speed > self.config.max_angular_speed:
            return "ANGULAR_SPEED"
        return ""

    def observe(self, observation, now):
        if self.state in ("FAILED", "COMPLETE"):
            return self._result(self.last_observation, now)
        reason = self._validation_reason(observation, now)
        self.last_observation = observation
        if reason:
            return self._fail_or_wait(reason, observation, now)
        if self.stable_since is None:
            self.stable_since = float(now)
        self.reason = "SETTLING"
        if float(now) - self.stable_since >= self.config.settle_duration:
            self.state = "READY"
            self.reason = ""
        else:
            self.state = "WAITING"
        return self._result(observation, now)

    def poll(self, now):
        if self.state in ("FAILED", "COMPLETE"):
            return self._result(self.last_observation, now)
        if self.last_observation is None:
            self.reason = "NO_OBSERVATION"
            return self._result(now=now)
        if float(now) - float(self.last_observation.stamp) > \
                self.config.max_update_age:
            return self._fail_or_wait(
                "MODEL_STATE_STALE", self.last_observation, now)
        return self._result(self.last_observation, now)

    def missing(self, now):
        if self.state in ("FAILED", "COMPLETE"):
            return self._result(self.last_observation, now)
        return self._fail_or_wait("MODEL_MISSING", self.last_observation, now)

    def complete(self, now):
        if self.state == "READY":
            self.state = "COMPLETE"
            self.reason = "COARSE_RELEASED"
        return self._result(self.last_observation, now)

    def mark_t0(self, now):
        """Latch the PRE_TRIAL/ROBOT_EXECUTION boundary exactly once."""
        if self.state == "COMPLETE":
            return self._result(self.last_observation, now)
        if self.state != "READY":
            self.reason = "T0_REQUIRES_READY"
            return self._result(self.last_observation, now)
        self.t0_ros_time = float(now)
        self.state = "COMPLETE"
        self.reason = "T0_LATCHED"
        return self._result(self.last_observation, now)
