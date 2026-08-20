"""Pure lifecycle gating for conservative multi-view BEV evidence."""

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple


@dataclass(frozen=True)
class LifecycleEvent:
    reset_required: bool
    reason: str


class MultiViewEvidenceLifecycle:
    """Track which settled P450 view may contribute to the current task."""

    def __init__(self, enabled: bool):
        self.enabled = bool(enabled)
        self.generation = 0
        self.task_reset_count = 0
        self.last_state = None  # type: Optional[str]
        self.active_viewpoint = None  # type: Optional[str]
        self._invalid_sampling_id = False
        self._view_frame_counts = {}  # type: Dict[str, int]

    def _clear_views(self) -> None:
        self.active_viewpoint = None
        self._invalid_sampling_id = False
        self._view_frame_counts = {}

    def observe_state(self, state: str) -> LifecycleEvent:
        if not isinstance(state, str):
            raise TypeError("viewpoint state must be a string")
        state = state.strip()
        previous = self.last_state
        self.last_state = state
        if not self.enabled:
            return LifecycleEvent(False, "MULTIVIEW_DISABLED")

        if state == "PREFLIGHT":
            if previous != "PREFLIGHT":
                self.generation += 1
                self._clear_views()
                return LifecycleEvent(True, "NEW_MISSION")
            return LifecycleEvent(False, "MISSION_ALREADY_RESET")

        if state.startswith("SAMPLING:"):
            viewpoint = state.split(":", 1)[1].strip()
            self._invalid_sampling_id = not bool(viewpoint)
            self.active_viewpoint = viewpoint if viewpoint else None
            return LifecycleEvent(False, "SAMPLING_STATE")

        self.active_viewpoint = None
        self._invalid_sampling_id = False
        return LifecycleEvent(False, "VIEW_NOT_SAMPLING")

    def acceptance(self) -> Tuple[bool, str]:
        if not self.enabled:
            return True, "MULTIVIEW_DISABLED"
        if self.generation <= 0:
            return False, "MISSION_NOT_STARTED"
        if self._invalid_sampling_id:
            return False, "INVALID_VIEWPOINT_ID"
        if self.active_viewpoint is None:
            return False, "VIEW_NOT_SAMPLING"
        return True, "SAMPLING:{}".format(self.active_viewpoint)

    def record_accepted_frame(self) -> None:
        allowed, _reason = self.acceptance()
        if not allowed:
            raise RuntimeError("cannot record evidence outside a sampling view")
        if not self.enabled:
            return
        viewpoint = self.active_viewpoint
        self._view_frame_counts[viewpoint] = (
            self._view_frame_counts.get(viewpoint, 0) + 1
        )

    @property
    def evidence_started(self) -> bool:
        return any(count > 0 for count in self._view_frame_counts.values())

    def task_reset(self) -> LifecycleEvent:
        if not self.enabled:
            return LifecycleEvent(False, "MULTIVIEW_DISABLED")
        self.task_reset_count += 1
        self._clear_views()
        self.last_state = "TASK_CENTER_RESET"
        return LifecycleEvent(True, "TASK_CENTER_RESET")

    def audit(self) -> dict:
        counts = dict(self._view_frame_counts)
        return {
            "multi_view_mode": self.enabled,
            "mission_generation": int(self.generation),
            "task_reset_count": int(self.task_reset_count),
            "last_viewpoint_state": self.last_state,
            "active_viewpoint": self.active_viewpoint,
            "evidence_viewpoints": list(counts),
            "view_frame_counts": counts,
        }
