"""JSON-safe decision reports for diagnostics and deterministic replay."""

from __future__ import annotations

import json
from dataclasses import fields, is_dataclass
from enum import Enum
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional

from .contracts import MotionAction
from .snapshot import DecisionSnapshot


def _json_value(value: Any) -> Any:
    if isinstance(value, Enum):
        return value.value
    if is_dataclass(value):
        return {key: _json_value(item) for key, item in ((f.name, getattr(value, f.name)) for f in fields(value))}
    if isinstance(value, Mapping):
        return {str(key): _json_value(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [_json_value(item) for item in value]
    return value


def snapshot_record(snapshot: DecisionSnapshot, action: MotionAction) -> dict:
    return {
        "schema": "uoa.phase0.decision.v1",
        "decision_id": snapshot.decision_id,
        "context_id": snapshot.context_id,
        "goal_id": snapshot.goal_id,
        "map_id": snapshot.map_id,
        "parameter_id": snapshot.parameter_id,
        "decision_time": snapshot.decision_time,
        "clock_state": snapshot.clock_state.value,
        "health": _json_value(snapshot.health),
        "state_sample": _json_value(snapshot.state_sample),
        "sonar_frames": _json_value(snapshot.sonar_frames),
        "goal": _json_value(snapshot.goal),
        "frame_config": _json_value(snapshot.frame_config),
        "parameters": _json_value(snapshot.parameters),
        "ready_for_snapshot": snapshot.ready_for_snapshot,
        "motion_allowed": snapshot.motion_allowed,
        "metadata": _json_value(snapshot.metadata),
        "action": _json_value(action),
    }


def write_jsonl(path: str | Path, records: Iterable[Mapping[str, Any]]) -> None:
    output = Path(path)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", encoding="utf-8") as stream:
        for record in records:
            stream.write(json.dumps(_json_value(record), ensure_ascii=False, sort_keys=True))
            stream.write("\n")


def read_jsonl(path: str | Path) -> list[dict]:
    records = []
    with Path(path).open("r", encoding="utf-8") as stream:
        for line_number, line in enumerate(stream, start=1):
            if not line.strip():
                continue
            try:
                records.append(json.loads(line))
            except json.JSONDecodeError as exc:
                raise ValueError(f"invalid JSONL at line {line_number}") from exc
    return records
