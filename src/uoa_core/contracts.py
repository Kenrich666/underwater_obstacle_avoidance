"""ROS-independent phase 0 data contracts.

The core deliberately uses plain dataclasses and standard-library types.  ROS
adapters are responsible for converting messages into these immutable values.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Mapping, Optional, Sequence, Tuple


class InputState(str, Enum):
    VALID = "VALID"
    MISSING = "MISSING"
    STALE = "STALE"
    INCONSISTENT = "INCONSISTENT"
    NONFINITE = "NONFINITE"
    FUTURE = "FUTURE"
    OUT_OF_ORDER = "OUT_OF_ORDER"
    DUPLICATE = "DUPLICATE"
    UNSUPPORTED = "UNSUPPORTED"


class ClockState(str, Enum):
    VALID = "VALID"
    WAITING = "WAITING"
    INVALID = "INVALID"
    REGRESSED = "REGRESSED"


class MotionActionKind(str, Enum):
    HOLD = "HOLD"
    BRAKE = "BRAKE"
    TRACK = "TRACK"
    SCAN = "SCAN"
    NONE = "NONE"


@dataclass(frozen=True)
class StateSample:
    sample_id: str
    acquisition_time: float
    receive_time: float
    frame_id: str
    child_frame_id: str
    position_xyz: Tuple[float, float, float]
    orientation_xyzw: Tuple[float, float, float, float]
    linear_velocity_xy: Tuple[float, float]
    linear_velocity_body: Optional[Tuple[float, float, float]]
    angular_velocity: Tuple[float, float, float]
    covariance: Optional[Tuple[float, ...]] = None
    source_topic: str = ""
    valid: bool = True


@dataclass(frozen=True)
class RaySample:
    azimuth: float
    elevation: float
    range: Optional[float]
    return_strength: Optional[float]
    return_confidence: Optional[float]
    has_return: bool
    valid: bool
    first_return: Optional[bool] = None
    no_return_reason: Optional[str] = None


@dataclass(frozen=True)
class NormalizedSonarFrame:
    observation_id: str
    acquisition_time: float
    receive_time: float
    source_topic: str
    sensor_frame_id: str
    sensor_pose: Mapping[str, Any]
    independent: bool
    sequence: Optional[int]
    calibration_id: str
    horizontal_fov: float
    vertical_fov: float
    min_range: float
    max_range: float
    rays: Tuple[RaySample, ...] = field(default_factory=tuple)
    distortion_status: str = "NONE"
    source_quality: Optional[float] = None
    valid: bool = True

    def __post_init__(self):
        object.__setattr__(self, "sensor_pose", freeze(self.sensor_pose))
        object.__setattr__(self, "rays", tuple(self.rays))


@dataclass(frozen=True)
class TaskGoal:
    goal_id: str
    frame_id: str
    center_xy: Tuple[float, float]
    r_success: float
    r_arrival: float
    require_heading: bool = False
    heading: Optional[float] = None
    heading_tolerance: Optional[float] = None
    issued_time: float = 0.0
    source: str = ""
    active: bool = True


@dataclass(frozen=True)
class MotionAction:
    action_id: str
    decision_id: str
    kind: MotionActionKind
    valid_until: float
    body_twist: Optional[Tuple[float, float, float, float, float, float]]
    source: str
    motion_allowed: bool
    reason_codes: Tuple[str, ...] = field(default_factory=tuple)


@dataclass(frozen=True)
class InputHealth:
    clock_state: ClockState
    state_state: InputState
    sonar_state: InputState
    tf_state: InputState
    goal_state: InputState
    frame_state: InputState
    reasons: Tuple[str, ...] = field(default_factory=tuple)

    @property
    def overall_valid(self) -> bool:
        return (
            self.clock_state == ClockState.VALID
            and self.state_state == InputState.VALID
            and self.sonar_state == InputState.VALID
            and self.tf_state == InputState.VALID
            and self.goal_state == InputState.VALID
            and self.frame_state == InputState.VALID
        )


def as_tuple(values: Sequence[float]) -> Tuple[float, ...]:
    return tuple(float(value) for value in values)


def freeze(value):
    """Detach recursively from mutable callback buffers."""
    from types import MappingProxyType
    if isinstance(value, Mapping):
        return MappingProxyType({key: freeze(item) for key, item in value.items()})
    if isinstance(value, (list, tuple)):
        return tuple(freeze(item) for item in value)
    return value
