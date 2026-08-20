"""Fail-closed one-shot gate shared by both initial perception strategies."""

from dataclasses import dataclass
import math


class SourceGateError(ValueError):
    pass


@dataclass(frozen=True)
class SourceMeasurement:
    strategy: str
    key: tuple
    frame_id: str
    position: tuple
    quaternion: tuple
    terminal_status: str


@dataclass(frozen=True)
class SourceEvent:
    state: str
    reason: str
    measurement: object = None


class SourceGate:
    def __init__(self, strategy):
        if strategy not in ("ground", "aerial"):
            raise SourceGateError("strategy must be ground or aerial")
        self.strategy = strategy
        self.state = "WAITING"
        self.forwarded_count = 0
        self.ignored_count = 0
        self.reason = ""
        self.forwarded_measurement = None

    @staticmethod
    def _finite(values):
        return all(math.isfinite(float(value)) for value in values)

    def _invalidate(self, reason):
        self.state = "REJECTED"
        self.reason = reason
        raise SourceGateError(reason)

    def _validate(self, measurement):
        if not isinstance(measurement, SourceMeasurement):
            self._invalidate("measurement type is invalid")
        if measurement.strategy != self.strategy:
            self._invalidate("measurement strategy does not match selected strategy")
        if (not isinstance(measurement.key, tuple) or
                len(measurement.key) != 3):
            self._invalidate("measurement key is invalid")
        secs, nsecs, seq = measurement.key
        if (not all(isinstance(value, int) for value in measurement.key) or
                secs <= 0 or nsecs < 0 or nsecs >= 1000000000 or seq < 0):
            self._invalidate("measurement key is invalid")
        if measurement.frame_id != "odom":
            self._invalidate("measurement frame must be odom")
        if (len(measurement.position) != 3 or
                not self._finite(measurement.position)):
            self._invalidate("measurement position must be finite")
        if (len(measurement.quaternion) != 4 or
                not self._finite(measurement.quaternion)):
            self._invalidate("measurement quaternion must be finite")
        norm = math.sqrt(sum(float(value) ** 2
                             for value in measurement.quaternion))
        if norm < 0.99 or norm > 1.01:
            self._invalidate("measurement quaternion must be normalized")
        required_status = "FOUND" if self.strategy == "ground" else "PUBLISHED"
        if measurement.terminal_status != required_status:
            self._invalidate("measurement terminal status is not accepted")

    def offer(self, measurement):
        if self.state != "WAITING":
            self.ignored_count += 1
            return SourceEvent("DUPLICATE_IGNORED", self.state, None)
        self._validate(measurement)
        self.state = "FORWARDED"
        self.forwarded_count = 1
        self.forwarded_measurement = measurement
        return SourceEvent("FORWARDED", "VALID", measurement)

    def reject(self, reason):
        if self.state != "WAITING":
            self.ignored_count += 1
            return SourceEvent("DUPLICATE_IGNORED", self.state, None)
        self.state = "REJECTED"
        self.reason = str(reason) or "source_rejected"
        return SourceEvent("REJECTED", self.reason, None)
