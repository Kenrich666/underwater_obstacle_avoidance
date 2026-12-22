"""Summarize a group of short missions and paired replays as two CSV files."""

import argparse
import csv
import json
from pathlib import Path
import re

import numpy as np

from layouts import mission_start, summarize, walls


def contact_count(path, start, end):
    if not path.exists():
        return None
    data = path.read_text()
    stamps = [
        int(s) + 1e-9 * int(ns)
        for s, ns in re.findall(r"(?m)^time \{\s+sec: (\d+)\s+nsec: (\d+)\s+\}", data)
    ]
    # A lost/late monitor is not evidence for zero contacts.
    if len(stamps) < 2 or stamps[0] > start or stamps[-1] < end or np.diff(stamps).max() > 0.0041:
        return None
    return len(re.findall(r"(?m)^contact \{", data))


def mission(path):
    with path.open() as f:
        rows = [json.loads(line) for line in f]
    try:
        first = mission_start(rows)
    except StopIteration:
        return dict(
            group=path.parent.name,
            scene=path.stem,
            planner=None,
            clear_after=None,
            contact_records=None,
            status="no_navigation",
            time=None,
            length=None,
            scan=None,
            error=None,
            gap=None,
        )
    scores, xy, _, _ = summarize(rows, list(walls(path.stem)))
    run = rows[first : first + len(xy)]
    start, end = run[0]["time"], run[-1]["time"]
    count = contact_count(path.with_suffix(".contacts"), start, end)
    return dict(
        group=path.parent.name,
        scene=path.stem,
        planner=run[0]["planner"],
        clear_after=run[0].get("clear_after", 1 if run[0]["planner"] == "hierarchical" else None),
        contact_records=count,
        **scores,
    )


def aggregate(path):
    totals = {}
    for line in path.read_text().splitlines():
        (methods,) = json.loads(line).values()
        for name, scores in methods.items():
            values = [scores[key] for key in ("surface", "clear", "tp", "fp", "unsafe")]
            totals.setdefault(name, np.zeros(5, dtype=int))[:] += values
    for name, (n, m, tp, fp, unsafe) in totals.items():
        yield dict(
            dataset=path.stem,
            method=name,
            surface=n,
            clear=m,
            tp=tp,
            fp=fp,
            unsafe=unsafe,
            f1=2 * tp / (n + tp + fp) if n + tp + fp else None,
            false_free=unsafe / n if n else None,
        )


def write(path, rows):
    if not rows:
        raise ValueError(f"No measurements for {path}")
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    root = args.directory
    write(root / "missions.csv", [mission(path) for path in sorted(root.glob("*/*.jsonl"))])
    replays = sorted(root.glob("dev-*.jsonl")) + sorted(root.glob("holdout-*.jsonl"))
    if replays:
        write(root / "maps.csv", [row for path in replays for row in aggregate(path)])
