"""Immutable decision snapshots and phase 0 placeholder actions."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Tuple

from .contracts import (
    freeze,
    ClockState,
    InputHealth,
    MotionAction,
    MotionActionKind,
    NormalizedSonarFrame,
    StateSample,
    TaskGoal,
)


@dataclass(frozen=True)
class DecisionSnapshot:
    decision_id: str
    context_id: str
    goal_id: str
    map_id: str
    parameter_id: str
    decision_time: float
    clock_state: ClockState
    state_sample: Optional[StateSample]
    sonar_frames: Tuple[NormalizedSonarFrame, ...]
    goal: Optional[TaskGoal]
    health: InputHealth
    frame_config: Mapping[str, Any]
    parameters: Mapping[str, Any]
    ready_for_snapshot: bool
    motion_allowed: bool = False
    metadata: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self):
        for name in ("frame_config", "parameters", "metadata", "sonar_frames"):
            object.__setattr__(self, name, freeze(getattr(self, name)))
        if self.motion_allowed:
            raise ValueError("phase 0 snapshots cannot authorize motion")


def make_hold_action(snapshot: DecisionSnapshot, reason_codes: Tuple[str, ...]) -> MotionAction:
    return MotionAction(
        action_id=f"{snapshot.decision_id}:hold",
        decision_id=snapshot.decision_id,
        kind=MotionActionKind.HOLD,
        valid_until=snapshot.decision_time,
        body_twist=None,
        source="INPUT_GUARD",
        motion_allowed=False,
        reason_codes=reason_codes,
    )
