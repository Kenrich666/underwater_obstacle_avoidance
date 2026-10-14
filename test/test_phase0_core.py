#!/usr/bin/env python3
"""Pure phase 0 tests; these do not require ROS, Gazebo or a GPU."""

import math
import os
import sys
import tempfile
import unittest
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src"))

from uoa_core.contracts import (  # noqa: E402
    ClockState,
    InputHealth,
    InputState,
    NormalizedSonarFrame,
    StateSample,
    TaskGoal,
)
from uoa_core.identity import (  # noqa: E402
    build_context_id,
    build_map_id,
    build_parameter_id,
)
from uoa_core.report import read_jsonl, snapshot_record, write_jsonl  # noqa: E402
from uoa_core.snapshot import DecisionSnapshot, make_hold_action  # noqa: E402
from uoa_core.validation import (  # noqa: E402
    validate_sonar_frame,
    validate_state_sample,
    validate_task_goal,
)


def state_sample(**overrides):
    values = dict(
        sample_id="state-1",
        acquisition_time=10.0,
        receive_time=10.01,
        frame_id="world",
        child_frame_id="rexrov2/base_link",
        position_xyz=(1.0, 2.0, -76.0),
        orientation_xyzw=(0.0, 0.0, 0.0, 1.0),
        linear_velocity_xy=(0.2, 0.0),
        linear_velocity_body=(0.2, 0.0, 0.0),
        angular_velocity=(0.0, 0.0, 0.01),
    )
    values.update(overrides)
    return StateSample(**values)


def sonar_frame(**overrides):
    values = dict(
        observation_id="sonar-1",
        acquisition_time=10.0,
        receive_time=10.01,
        source_topic="/sonar/points",
        sensor_frame_id="sonar_frame",
        sensor_pose={"position": (0.0, 0.0, 0.0)},
        independent=True,
        sequence=1,
        calibration_id="cal-v1",
        horizontal_fov=math.pi / 2,
        vertical_fov=math.pi / 18,
        min_range=0.2,
        max_range=10.0,
    )
    values.update(overrides)
    return NormalizedSonarFrame(**values)


def task_goal(**overrides):
    values = dict(
        goal_id="goal-1",
        frame_id="world",
        center_xy=(10.0, 2.0),
        r_success=0.5,
        r_arrival=1.0,
        issued_time=1.0,
    )
    values.update(overrides)
    return TaskGoal(**values)


class Phase0CoreTests(unittest.TestCase):
    def test_state_is_valid_at_decision_time(self):
        result = validate_state_sample(state_sample(), 10.1, 0.2, 0.02, "world", "rexrov2/base_link")
        self.assertTrue(result.valid)

    def test_state_age_future_and_nonfinite_are_distinct(self):
        self.assertEqual(
            validate_state_sample(state_sample(acquisition_time=9.0), 10.0, 0.2, 0.02).state,
            InputState.STALE,
        )
        self.assertEqual(
            validate_state_sample(state_sample(acquisition_time=11.0), 10.0, 0.2, 0.02).state,
            InputState.FUTURE,
        )
        self.assertEqual(
            validate_state_sample(state_sample(position_xyz=(math.nan, 0.0, 0.0)), 10.0, 0.2, 0.02).state,
            InputState.NONFINITE,
        )

    def test_state_frame_and_quaternion_validation(self):
        self.assertEqual(
            validate_state_sample(state_sample(frame_id="world_ned"), 10.1, 0.2, 0.02, "world").state,
            InputState.INCONSISTENT,
        )
        self.assertEqual(
            validate_state_sample(state_sample(orientation_xyzw=(0.0, 0.0, 0.0, 0.0)), 10.1, 0.2, 0.02).state,
            InputState.INCONSISTENT,
        )

    def test_sonar_and_goal_contracts(self):
        self.assertTrue(validate_sonar_frame(sonar_frame(), 10.1, 0.3, 0.02).valid)
        self.assertEqual(
            validate_sonar_frame(sonar_frame(calibration_id=""), 10.1, 0.3, 0.02).state,
            InputState.UNSUPPORTED,
        )
        self.assertTrue(validate_task_goal(task_goal(), "world").valid)
        self.assertEqual(
            validate_task_goal(task_goal(r_success=2.0, r_arrival=1.0), "world").state,
            InputState.INCONSISTENT,
        )
        self.assertEqual(
            validate_task_goal(task_goal(require_heading=True), "world").state,
            InputState.INCONSISTENT,
        )

    def test_identity_is_order_independent_and_changes_on_safety_change(self):
        first = build_parameter_id({"b": 2, "a": 1.0})
        second = build_parameter_id({"a": 1.0, "b": 2})
        changed = build_parameter_id({"a": 1.1, "b": 2})
        self.assertEqual(first, second)
        self.assertNotEqual(first, changed)
        map_id = build_map_id("world", (0.0, 0.0), 0.5, (20.0, 20.0), "frames-v1")
        self.assertNotEqual(build_context_id("g1", map_id, first), build_context_id("g2", map_id, first))

    def test_jsonl_snapshot_round_trip_and_hold_action(self):
        health = InputHealth(
            clock_state=ClockState.VALID,
            state_state=InputState.VALID,
            sonar_state=InputState.VALID,
            tf_state=InputState.VALID,
            goal_state=InputState.VALID,
            frame_state=InputState.VALID,
        )
        snapshot = DecisionSnapshot(
            decision_id="ctx:1",
            context_id="ctx",
            goal_id="goal-1",
            map_id="map",
            parameter_id="params",
            decision_time=10.1,
            clock_state=ClockState.VALID,
            state_sample=state_sample(),
            sonar_frames=(sonar_frame(),),
            goal=task_goal(),
            health=health,
            frame_config={"map_frame": "world"},
            parameters={"allow_motion": False},
            ready_for_snapshot=True,
        )
        action = make_hold_action(snapshot, ("PHASE0_NO_MOTION",))
        record = snapshot_record(snapshot, action)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "decisions.jsonl")
            write_jsonl(path, [record])
            loaded = read_jsonl(path)
        self.assertEqual(loaded[0]["decision_id"], "ctx:1")
        self.assertEqual(loaded[0]["action"]["kind"], "HOLD")
        self.assertFalse(loaded[0]["action"]["motion_allowed"])


if __name__ == "__main__":
    unittest.main()
