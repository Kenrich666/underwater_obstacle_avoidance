"""Offline comparison of the short Gazebo courses. Coordinates in ENU metres."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from evaluate_course import ROOT, distances

NAMES = dict(open_water="Open water", single="Single wall", wide="8 m gate", gate="5 m gate", slalom="Slalom",
             pillars="Pillar field", funnel="Offset gates", pocket="U-shaped trap")
LIMIT = 110


def walls(scene):
    """These fixtures use axis-aligned, depth-spanning boxes."""
    world = ET.parse(ROOT / "worlds" / (scene + ".world"))
    for model in world.findall("./world/model"):
        pose = np.fromstring(model.findtext("pose"), sep=" ")
        size = np.fromstring(model.findtext("link/collision/geometry/box/size"), sep=" ")
        if np.any(pose[3:]) or abs(pose[2] + 76) >= size[2] / 2:
            raise ValueError("Unexpected wall pose")
        yield pose[:2] + size[:2] / 2 * np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])


def mission_start(rows):
    # The controller may briefly TRACK or SCAN before PID initialization.
    # Ignore only the startup depth recovery. Later depth corrections count.
    first = next(i for i, r in enumerate(rows) if r["mode"] in ("SCAN", "TRACK", "TURN"))
    for j in range(first+1, len(rows)):
        if rows[j].get("time", j) - rows[first].get("time", first) >= 5:
            break
        if rows[j]["mode"] == "DEPTH":
            return next(i for i in range(j+1, len(rows)) if rows[i]["mode"] in ("SCAN", "TRACK", "TURN"))
    return first


def summarize(rows, polygons):
    first = mission_start(rows)
    run = rows[first:]
    seconds = np.array([r["time"] for r in run]) - run[0]["time"]
    if np.any(np.diff(seconds) <= 0) or any(r["target"] != [8, -10] for r in run):
        raise ValueError("Expected one continuous short course")
    end = next((i for i, r in enumerate(run)
                if r["mode"] == "ARRIVED" or seconds[i] >= LIMIT), len(run) - 1)
    run = run[:end + 1]
    xy = np.array([r["position"][:2] for r in run])
    scan = np.array([r["mode"] == "SCAN" for r in run])
    gap = np.min([distances(xy, p) for p in polygons], axis=0) if polygons else np.full(len(xy), np.inf)
    status = "arrived" if run[-1]["mode"] == "ARRIVED" else (
        "timeout" if seconds[end] >= LIMIT else "incomplete")
    metrics = dict(status=status, time=seconds[end],
                   length=np.linalg.norm(np.diff(xy, axis=0), axis=1).sum(),
                   scan=np.diff(seconds[:end + 1])[scan[:-1]].sum(),
                   error=np.linalg.norm(xy[-1] - run[-1]["target"]), gap=gap.min())
    return metrics, xy, scan, gap.argmin()


def compare(directory, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(4, 2, figsize=(12, 16))
    fig.subplots_adjust(top=.92, bottom=.07, left=.055, right=.98, hspace=.28, wspace=.12)
    for ax, scene in zip(axes.flat, NAMES):
        polygons = list(walls(scene))
        with (directory / (scene + ".jsonl")).open() as f:
            stats, xy, scan, nearest = summarize([json.loads(line) for line in f], polygons)
        print(scene, " ".join(f"{k}={v:.3f}" if k != "status" else v for k, v in stats.items()))
        ax.set_aspect("equal")
        ax.set_xlim(min(4, xy[:, 0].min()-2), max(44, xy[:, 0].max()+2))
        ax.set_ylim(min(-24, xy[:, 1].min()-2), max(4, xy[:, 1].max()+2))
        ax.set_axisbelow(True)
        ax.grid(color="#e6edf3")
        for p in polygons:
            ax.fill(*p.T, color="#34495e")
        ax.plot(*xy.T, color="#087f91", lw=2.3, label="Track")
        ax.scatter(*xy[scan].T, s=27, color="#ed9f16", label="Scan", zorder=3)
        if polygons:
            ax.scatter(*xy[nearest], marker="x", s=65, color="#c13650", label="Closest", zorder=4)
        ax.scatter(40, -10, s=80, color="#284bab", marker="<", label="Start", zorder=5)
        ax.scatter(8, -10, s=160, color="#179852", marker="*", label="Goal", zorder=5)
        if stats["status"] != "arrived":
            ax.scatter(*xy[-1], s=95, facecolors="none", edgecolors="red", zorder=6)
        ax.set_title(NAMES[scene], loc="left", weight="bold")
        ax.set_title("{status}  {time:.1f} s".format(**stats), loc="right", fontsize=10)
    fig.suptitle("RexROV2   /   Fixed-depth navigation at z = -76 m", fontsize=17)
    fig.legend(*axes.flat[1].get_legend_handles_labels(), loc="lower center", ncol=5)
    fig.savefig(output, dpi=145)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    compare(args.directory, args.output)
