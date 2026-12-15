"""Pure validation rules for phase 0 inputs."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Iterable, Optional, Sequence, Tuple

from .contracts import (
    InputState,
    NormalizedSonarFrame,
    StateSample,
    TaskGoal,
)


@dataclass(frozen=True)
class ValidationResult:
    state: InputState
    reasons: Tuple[str, ...] = field(default_factory=tuple)

    @property
    def valid(self) -> bool:
        return self.state == InputState.VALID


def _finite(values: Iterable[float]) -> bool:
    return all(math.isfinite(float(value)) for value in values)


def _has_text(value: str) -> bool:
    return isinstance(value, str) and bool(value.strip())


def validate_time(
    acquisition_time: float,
    decision_time: float,
    max_age: float,
    max_future_skew: float,
) -> ValidationResult:
    if not all(math.isfinite(float(value)) for value in (acquisition_time, decision_time)):
        return ValidationResult(InputState.NONFINITE, ("NONFINITE_TIME",))
    if not _finite((max_age, max_future_skew)) or max_age <= 0 or max_future_skew < 0:
        return ValidationResult(InputState.INCONSISTENT, ("INVALID_TIME_LIMIT",))
    age = decision_time - acquisition_time
    if age < 0:
        return ValidationResult(InputState.FUTURE, ("TIME_IN_FUTURE",))
    if age > max_age:
        return ValidationResult(InputState.STALE, ("INPUT_AGE_EXCEEDED",))
    return ValidationResult(InputState.VALID)


def validate_state_sample(
    sample: Optional[StateSample],
    decision_time: float,
    max_age: float,
    max_future_skew: float,
    expected_frame_id: Optional[str] = None,
    expected_child_frame_id: Optional[str] = None,
) -> ValidationResult:
    if sample is None:
        return ValidationResult(InputState.MISSING, ("STATE_MISSING",))
    if not sample.valid:
        return ValidationResult(InputState.INCONSISTENT, ("STATE_MARKED_INVALID",))
    if not _has_text(sample.sample_id) or not _has_text(sample.frame_id):
        return ValidationResult(InputState.INCONSISTENT, ("STATE_ID_OR_FRAME_MISSING",))
    if expected_frame_id and sample.frame_id != expected_frame_id:
        return ValidationResult(InputState.INCONSISTENT, ("STATE_FRAME_MISMATCH",))
    if expected_child_frame_id and sample.child_frame_id != expected_child_frame_id:
        return ValidationResult(InputState.INCONSISTENT, ("STATE_CHILD_FRAME_MISMATCH",))
    numeric_fields: Sequence[Sequence[float]] = (
        sample.position_xyz,
        sample.orientation_xyzw,
        sample.linear_velocity_xy,
        sample.angular_velocity,
    )
    if sample.linear_velocity_body is not None:
        numeric_fields = (*numeric_fields, sample.linear_velocity_body)
    if not all(_finite(field) for field in numeric_fields):
        return ValidationResult(InputState.NONFINITE, ("STATE_NONFINITE",))
    quaternion_norm = math.sqrt(sum(value * value for value in sample.orientation_xyzw))
    if abs(quaternion_norm - 1.0) > 1e-4:
        return ValidationResult(InputState.INCONSISTENT, ("ZERO_QUATERNION",))
    time_result = validate_time(
        sample.acquisition_time,
        decision_time,
        max_age,
        max_future_skew,
    )
    if not time_result.valid:
        return time_result
    return ValidationResult(InputState.VALID)


def validate_task_goal(
    goal: Optional[TaskGoal],
    expected_frame_id: Optional[str] = None,
) -> ValidationResult:
    if goal is None:
        return ValidationResult(InputState.MISSING, ("GOAL_MISSING",))
    if not goal.active:
        return ValidationResult(InputState.INCONSISTENT, ("GOAL_INACTIVE",))
    if not _has_text(goal.goal_id) or not _has_text(goal.frame_id):
        return ValidationResult(InputState.INCONSISTENT, ("GOAL_ID_OR_FRAME_MISSING",))
    if expected_frame_id and goal.frame_id != expected_frame_id:
        return ValidationResult(InputState.INCONSISTENT, ("GOAL_FRAME_MISMATCH",))
    if len(goal.center_xy) != 2 or type(goal.require_heading) is not bool:
        return ValidationResult(InputState.INCONSISTENT, ("GOAL_SHAPE_INVALID",))
    if not _finite((*goal.center_xy, goal.r_success, goal.r_arrival, goal.issued_time)):
        return ValidationResult(InputState.NONFINITE, ("GOAL_NONFINITE",))
    if goal.r_success <= 0 or goal.r_arrival < goal.r_success:
        return ValidationResult(InputState.INCONSISTENT, ("GOAL_RADIUS_INVALID",))
    if goal.require_heading:
        if goal.heading is None or goal.heading_tolerance is None:
            return ValidationResult(InputState.INCONSISTENT, ("GOAL_HEADING_MISSING",))
        if not _finite((goal.heading, goal.heading_tolerance)):
            return ValidationResult(InputState.NONFINITE, ("GOAL_HEADING_NONFINITE",))
        if not 0 < goal.heading_tolerance <= math.pi:
            return ValidationResult(InputState.INCONSISTENT, ("GOAL_HEADING_TOLERANCE_INVALID",))
    return ValidationResult(InputState.VALID)


def validate_sonar_frame(
    frame: Optional[NormalizedSonarFrame],
    decision_time: float,
    max_age: float,
    max_future_skew: float,
) -> ValidationResult:
    if frame is None:
        return ValidationResult(InputState.MISSING, ("SONAR_MISSING",))
    if not frame.valid:
        return ValidationResult(InputState.INCONSISTENT, ("SONAR_MARKED_INVALID",))
    if not _has_text(frame.observation_id) or not _has_text(frame.sensor_frame_id):
        return ValidationResult(InputState.INCONSISTENT, ("SONAR_ID_OR_FRAME_MISSING",))
    if not _has_text(frame.calibration_id):
        return ValidationResult(InputState.UNSUPPORTED, ("SONAR_CALIBRATION_MISSING",))
    numeric = (
        frame.horizontal_fov,
        frame.vertical_fov,
        frame.min_range,
        frame.max_range,
    )
    if not _finite(numeric):
        return ValidationResult(InputState.NONFINITE, ("SONAR_GEOMETRY_NONFINITE",))
    if frame.horizontal_fov <= 0 or frame.vertical_fov <= 0:
        return ValidationResult(InputState.INCONSISTENT, ("SONAR_FOV_INVALID",))
    if frame.min_range < 0 or frame.max_range <= frame.min_range:
        return ValidationResult(InputState.INCONSISTENT, ("SONAR_RANGE_INVALID",))
    time_result = validate_time(
        frame.acquisition_time,
        decision_time,
        max_age,
        max_future_skew,
    )
    if not time_result.valid:
        return time_result
    return ValidationResult(InputState.VALID)
