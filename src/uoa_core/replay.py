"""Small deterministic replay helpers for phase 0 records."""

from __future__ import annotations

from typing import Iterable, Mapping


def compare_records(
    expected: Iterable[Mapping],
    actual: Iterable[Mapping],
) -> list[str]:
    expected_list = list(expected)
    actual_list = list(actual)
    differences: list[str] = []
    if len(expected_list) != len(actual_list):
        differences.append(
            f"record_count: expected={len(expected_list)} actual={len(actual_list)}"
        )
    for index, (left, right) in enumerate(zip(expected_list, actual_list)):
        for key in ("decision_id", "context_id", "parameter_id", "clock_state", "health", "action"):
            if left.get(key) != right.get(key):
                differences.append(
                    f"record[{index}].{key}: expected={left.get(key)!r} actual={right.get(key)!r}"
                )
    return differences
