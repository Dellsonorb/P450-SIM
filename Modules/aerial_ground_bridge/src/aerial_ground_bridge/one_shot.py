"""Pure exact-key, post-arm one-shot relay state machine."""

from dataclasses import dataclass
import json

from aerial_ground_bridge.bridge_core import MeasurementKey, measurement_key


class RelayRejected(ValueError):
    def __init__(self, reason, detail=""):
        super().__init__(detail or reason)
        self.reason = reason
        self.detail = detail or reason


@dataclass(frozen=True)
class BridgePublication:
    key: MeasurementKey
    state: str
    reason: str
    calibration_id: str
    source_frame: str
    target_frame: str
    payload: dict


@dataclass(frozen=True)
class RelayEvent:
    state: str
    reason: str = ""
    key: MeasurementKey = None
    payload: object = None


def parse_bridge_publication(raw_json):
    try:
        payload = json.loads(raw_json)
        if not isinstance(payload, dict):
            raise ValueError("bridge status is not an object")
        key = measurement_key(
            payload["measurement_stamp_secs"],
            payload["measurement_stamp_nsecs"],
            payload["source_seq"],
        )
        values = {
            field: payload[field]
            for field in ("state", "reason", "calibration_id",
                          "source_frame", "target_frame")
        }
        if not all(isinstance(value, str) and value for value in values.values()):
            raise ValueError("bridge status identity fields must be non-empty strings")
    except (KeyError, TypeError, ValueError) as error:
        raise RelayRejected("INVALID_BRIDGE_STATUS", str(error))
    return BridgePublication(
        key, values["state"], values["reason"], values["calibration_id"],
        values["source_frame"], values["target_frame"], payload,
    )


def is_published_bridge_status(raw_json):
    """Return whether an audit message claims a completed publication.

    The bridge emits normal WAITING/REJECTED audit messages that intentionally
    do not carry a source key.  They are not relay inputs.  A claimed
    PUBLISHED message is still passed to the strict parser below and therefore
    cannot bypass identity or source-key validation.
    """
    try:
        payload = json.loads(raw_json)
        if not isinstance(payload, dict) or not isinstance(payload.get("state"), str):
            raise ValueError("bridge status is not an object with a state")
    except (TypeError, ValueError) as error:
        raise RelayRejected("INVALID_BRIDGE_STATUS", str(error))
    return payload["state"] == "PUBLISHED"


class OneShotRelay:
    def __init__(self, calibration_id, source_frame, target_frame,
                 cache_timeout_ns):
        if not calibration_id or not source_frame or not target_frame:
            raise ValueError("relay trust identity must be explicit")
        if int(cache_timeout_ns) <= 0:
            raise ValueError("cache timeout must be positive")
        self.calibration_id = calibration_id
        self.source_frame = source_frame
        self.target_frame = target_frame
        self.cache_timeout_ns = int(cache_timeout_ns)
        self.state = "DISARMED"
        self.armed_at_ns = None
        self.forwarded_key = None
        self.forwarded_count = 0
        self.ignored_count = 0
        self._poses = {}
        self._statuses = {}

    def arm(self, now_ns):
        if self.state != "DISARMED":
            raise RelayRejected("ALREADY_ARMED", "relay is already armed")
        self._poses.clear()
        self._statuses.clear()
        self.armed_at_ns = int(now_ns)
        self.state = "ARMED"
        return RelayEvent("ARMED", "POST_ARM_MEASUREMENTS_ONLY")

    @staticmethod
    def _measurement_ns(key):
        return key.secs * 1000000000 + key.nsecs

    def _input_allowed(self, key):
        if self.state == "DISARMED":
            return RelayEvent("REJECTED", "NOT_ARMED", key)
        if self._measurement_ns(key) <= self.armed_at_ns:
            return RelayEvent("REJECTED", "PRE_ARM_MEASUREMENT", key)
        return None

    def validate_publication(self, publication):
        if publication.state != "PUBLISHED":
            raise RelayRejected("BRIDGE_NOT_PUBLISHED")
        if publication.reason != "VALID":
            raise RelayRejected("BRIDGE_NOT_VALID")
        if publication.calibration_id != self.calibration_id:
            raise RelayRejected("CALIBRATION_MISMATCH")
        if publication.source_frame != self.source_frame:
            raise RelayRejected("SOURCE_FRAME_MISMATCH")
        if publication.target_frame != self.target_frame:
            raise RelayRejected("TARGET_FRAME_MISMATCH")
        return True

    def offer_pose(self, key, frame_id, payload, received_ns):
        rejected = self._input_allowed(key)
        if rejected is not None:
            return rejected
        if frame_id != self.target_frame:
            return RelayEvent("REJECTED", "POSE_FRAME_MISMATCH", key)
        self._poses[key] = (int(received_ns), payload)
        return self._pair(key)

    def offer_status(self, publication, received_ns):
        self.validate_publication(publication)
        rejected = self._input_allowed(publication.key)
        if rejected is not None:
            return rejected
        self._statuses[publication.key] = (int(received_ns), publication)
        return self._pair(publication.key)

    def _pair(self, key):
        if key not in self._poses or key not in self._statuses:
            return RelayEvent("WAITING_FOR_PAIR", "EXACT_SOURCE_KEY", key)
        unused_received, payload = self._poses.pop(key)
        del unused_received
        self._statuses.pop(key)
        if self.state == "ARMED":
            self.state = "FORWARDED"
            self.forwarded_key = key
            self.forwarded_count += 1
            return RelayEvent("FORWARDED", "VALID_EXACT_PAIR", key, payload)
        self.ignored_count += 1
        return RelayEvent("DUPLICATE_IGNORED", "ONE_SHOT_COMPLETE", key)

    def expire(self, now_ns):
        events = []
        now_ns = int(now_ns)
        for cache in (self._poses, self._statuses):
            expired = [
                key for key, item in cache.items()
                if now_ns - item[0] > self.cache_timeout_ns
            ]
            for key in expired:
                cache.pop(key, None)
                events.append(RelayEvent("REJECTED", "UNPAIRED_TIMEOUT", key))
        return events
