"""Pure fail-closed state logic for the complete M2 Step 3 task."""

import math


ACTIVE_STATES = (
    "WAIT_RUNTIME",
    "AERIAL_ACQUIRE",
    "NAVIGATING",
    "STABLE_STOP",
    "REFINING",
    "MANIPULATION_HANDOFF",
    "PICKING",
    "LANDING",
)


class Step3StateMachine(object):
    """Enforce the only legal high-level order without depending on ROS."""

    def __init__(self, timeouts, minimum_lift, started_at):
        missing = set(ACTIVE_STATES) - set(timeouts)
        if missing:
            raise ValueError("missing stage timeouts: {}".format(
                ",".join(sorted(missing))))
        self.timeouts = {}
        for state in ACTIVE_STATES:
            value = float(timeouts[state])
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError("stage timeouts must be positive and finite")
            self.timeouts[state] = value
        self.minimum_lift = float(minimum_lift)
        if not math.isfinite(self.minimum_lift) or self.minimum_lift <= 0.0:
            raise ValueError("minimum lift must be positive and finite")
        self.state = "WAIT_RUNTIME"
        self.stage_started = self._time(started_at)
        self.history = [self.state]
        self.actions = []
        self.failure = ""
        self.last_rejection = ""
        self.refine_epoch_ros_ns = None
        self.pick_succeeded = False
        self.pending_aerial_forwarded = False

    @staticmethod
    def _time(value):
        result = float(value)
        if not math.isfinite(result):
            raise ValueError("event time must be finite")
        return result

    @property
    def terminal(self):
        return self.state in ("SUCCESS", "FAILED")

    def _transition(self, state, now):
        self.state = state
        self.stage_started = self._time(now)
        self.history.append(state)

    def _action(self, name):
        self.actions.append(name)
        return [name]

    def runtime_ready(self, now):
        if self.state != "WAIT_RUNTIME":
            return []
        self._transition("AERIAL_ACQUIRE", now)
        actions = self._action("START_AERIAL")
        if self.pending_aerial_forwarded:
            self.pending_aerial_forwarded = False
            self._transition("NAVIGATING", now)
            actions.extend(self._action("AERIAL_FORWARDED"))
        return actions

    def aerial_pose_forwarded(self, now):
        if self.state == "WAIT_RUNTIME":
            self._time(now)
            self.pending_aerial_forwarded = True
            return []
        if self.state != "AERIAL_ACQUIRE":
            return []
        self._transition("NAVIGATING", now)
        return []

    def navigation_arrived(self, now):
        if self.state != "NAVIGATING":
            return []
        self._transition("STABLE_STOP", now)
        return []

    def stable_stop(self, now, ros_stamp_ns):
        if self.state != "STABLE_STOP":
            return []
        stamp = int(ros_stamp_ns)
        if stamp <= 0:
            self.last_rejection = "INVALID_REFINE_EPOCH"
            return []
        self.refine_epoch_ros_ns = stamp
        self._transition("REFINING", now)
        return self._action("REFINE_START")

    def refine_pose(self, now, measurement_stamp_ns):
        if self.state != "REFINING":
            return []
        stamp = int(measurement_stamp_ns)
        if self.refine_epoch_ros_ns is None or stamp <= self.refine_epoch_ros_ns:
            self.last_rejection = "REFINE_NOT_NEW"
            return []
        self._transition("MANIPULATION_HANDOFF", now)
        return self._action("START_MANIPULATION_HANDOFF")

    def manipulation_ready(self, now):
        if self.state != "MANIPULATION_HANDOFF":
            return []
        self._transition("PICKING", now)
        return self._action("PICK_READY")

    def pick_success(self, now):
        if self.state != "PICKING":
            return []
        self._time(now)
        self.pick_succeeded = True
        return []

    def lift_verified(self, now, distance):
        if self.state != "PICKING":
            return []
        value = float(distance)
        if not math.isfinite(value):
            self.last_rejection = "INVALID_LIFT"
            return []
        if not self.pick_succeeded:
            self.last_rejection = "PICK_NOT_SUCCESSFUL"
            return []
        if value < self.minimum_lift:
            self.last_rejection = "LIFT_BELOW_THRESHOLD"
            return []
        self._transition("LANDING", now)
        return self._action("LAND")

    def p450_disarmed(self, now):
        if self.state != "LANDING":
            return []
        self._transition("SUCCESS", now)
        return []

    def fail(self, stage, reason, now):
        if self.terminal:
            return []
        self._time(now)
        self.failure = "{}:{}".format(str(stage), str(reason))
        self.state = "FAILED"
        self.history.append(self.state)
        return self._action("FAIL_SAFE")

    def tick(self, now):
        if self.terminal:
            return []
        current = self._time(now)
        if current - self.stage_started > self.timeouts[self.state]:
            return self.fail(self.state, "TIMEOUT", current)
        return []
