"""Pure Python contracts and validation for the phase 0 input boundary."""

from .contracts import (
    ClockState,
    InputState,
    MotionAction,
    MotionActionKind,
    NormalizedSonarFrame,
    RaySample,
    StateSample,
    TaskGoal,
)
from .identity import build_context_id, build_map_id, build_parameter_id
from .validation import ValidationResult, validate_state_sample, validate_task_goal

__all__ = [
    "ClockState",
    "InputState",
    "MotionAction",
    "MotionActionKind",
    "NormalizedSonarFrame",
    "RaySample",
    "StateSample",
    "TaskGoal",
    "ValidationResult",
    "build_context_id",
    "build_map_id",
    "build_parameter_id",
    "validate_state_sample",
    "validate_task_goal",
]
