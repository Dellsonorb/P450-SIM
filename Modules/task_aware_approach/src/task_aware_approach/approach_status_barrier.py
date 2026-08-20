"""M5-only lifecycle barrier for safe aerial/Ground simulator handoff."""

import copy


def source_key(payload):
    if not isinstance(payload, dict):
        raise ValueError("status payload must be an object")
    try:
        values = (
            int(payload["measurement_stamp_secs"]),
            int(payload["measurement_stamp_nsecs"]),
            int(payload["source_seq"]),
        )
    except (KeyError, TypeError, ValueError, OverflowError):
        raise ValueError("status source key is missing or invalid")
    if values[0] < 0 or not 0 <= values[1] < 1_000_000_000 or values[2] < 0:
        raise ValueError("status source key is outside its valid range")
    return values


class ApproachStatusBarrier:
    """Hold one ARRIVED event until the matching P450 source is quiescent."""

    def __init__(self):
        self.held = None
        self.held_key = None
        self.released_key = None

    def offer(self, payload):
        if not isinstance(payload, dict) or not str(payload.get("state", "")):
            raise ValueError("approach status is invalid")
        document = copy.deepcopy(payload)
        if document["state"] != "ARRIVED":
            return [document]
        key = source_key(document)
        if self.released_key == key:
            return []
        if self.held_key is not None and self.held_key != key:
            raise ValueError("conflicting ARRIVED source key")
        if self.held is None:
            self.held = document
            self.held_key = key
        return []

    def release(self, payload):
        key = source_key(payload)
        if self.held is None or key != self.held_key:
            return []
        document = self.held
        self.held = None
        self.held_key = None
        self.released_key = key
        return [document]
