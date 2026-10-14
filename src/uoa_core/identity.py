"""Stable identities for reproducible phase 0 decisions."""

from __future__ import annotations

import hashlib
import json
import math
from typing import Any, Mapping


def _normalize(value: Any) -> Any:
    if isinstance(value, Mapping):
        return {str(key): _normalize(value[key]) for key in sorted(value, key=str)}
    if isinstance(value, (tuple, list)):
        return [_normalize(item) for item in value]
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError("identity input contains a non-finite float")
        return value
    if hasattr(value, "value") and isinstance(value.value, str):
        return value.value
    if value is None or isinstance(value, (str, int, bool)):
        return value
    raise TypeError("unsupported identity input type: %s" % type(value).__name__)


def canonical_bytes(value: Any) -> bytes:
    normalized = _normalize(value)
    return json.dumps(
        normalized,
        ensure_ascii=False,
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")


def stable_hash(value: Any) -> str:
    return hashlib.sha256(canonical_bytes(value)).hexdigest()


def build_parameter_id(parameters: Mapping[str, Any]) -> str:
    return stable_hash({"kind": "parameters", "value": parameters})


def build_map_id(
    map_frame: str,
    grid_origin: Any,
    grid_resolution: float,
    map_region: Any,
    frame_config_id: str,
) -> str:
    return stable_hash(
        {
            "kind": "map",
            "map_frame": map_frame,
            "grid_origin": grid_origin,
            "grid_resolution": grid_resolution,
            "map_region": map_region,
            "frame_config_id": frame_config_id,
        }
    )


def build_context_id(goal_id: str, map_id: str, parameter_id: str) -> str:
    return stable_hash(
        {
            "kind": "context",
            "goal_id": goal_id,
            "map_id": map_id,
            "parameter_id": parameter_id,
        }
    )
