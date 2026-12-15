"""Offline evaluation of one uninterrupted Gazebo endurance run."""
import argparse
import json
from pathlib import Path

import numpy as np

from layouts import distances, walls

# ENU x boundaries halfway between successive groups. Never sent to the ROV.
CUTS = [12, -21, -48, -81, -110]
LABELS = ["入口宽门", "交错墙", "错列柱阵", "平行水道", "分流障碍", "错位双门"]


def segments(x):
    start = 0
    for cut in CUTS:
        crossed = np.flatnonzero(x[start:] <= cut)
        if not crossed.size:
            break
        end = start + crossed[0]
        yield slice(start, end + 1)
        start = end
    if start < len(x):
        yield slice(start, len(x))


def evaluate(rows, output):
    first = next(i for i, r in enumerate(rows) if r["mode"] in ("TRACK", "TURN", "SCAN"))
    last = next((i for i, r in enumerate(rows) if r["mode"] == "ARRIVED"), len(rows) - 1)
    run = rows[first:last + 1]
    t = np.array([r["time"] for r in run])
    if (np.any(np.diff(t) <= 0) or
            any(r["target"] != [-140, -10] or r["planner"] != "hierarchical"
                or r["depth"] != -76 or r["goal"] != run[0]["goal"] for r in run)):
        raise ValueError("Expected one default endurance mission")
    xyz = np.array([r["position"] for r in run])
    xy = xyz[:, :2]
    scan = np.array([r["mode"] == "SCAN" for r in run])
    boxes = list(walls("endurance"))
    gap = np.min([distances(xy, p) for p in boxes], axis=0)
    depth_error = xyz[:, 2] + 76
    print(run[-1]["mode"], "goal error", np.linalg.norm(xy[-1] - run[-1]["target"]),
          "depth max/RMS", abs(depth_error).max(), np.sqrt(np.mean(depth_error**2)))
    print("Start, finish", t[0], t[-1], "closest at", xy[gap.argmin()])
    print("Zone, time (s), length (m), scan (s), min centre distance (m)")
    for name, part in list(zip(LABELS, segments(xy[:, 0]))) + [("Total", slice(None))]:
        dt = np.diff(t[part])
        length = np.linalg.norm(np.diff(xy[part], axis=0), axis=1).sum()
        print(name, f"{dt.sum():.2f} {length:.2f} {dt[scan[part][:-1]].sum():.2f} {gap[part].min():.3f}")
    plot(output, boxes, xy, scan, gap, t - t[0])


def plot(output, boxes, xy, scan, gap, elapsed):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams["font.sans-serif"] = ["Noto Sans CJK JP", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig, (plan, chart) = plt.subplots(2, 1, figsize=(14, 6), gridspec_kw={"height_ratios": [2, 1]})
    fig.subplots_adjust(left=.065, right=.98, top=.9, bottom=.10, hspace=.42)
    plan.set_aspect("equal")
    plan.set_xlim(min(-146, xy[:, 0].min()-2), max(46, xy[:, 0].max()+2))
    ymax = max(9, xy[:, 1].max()+5)
    plan.set_ylim(min(-27, xy[:, 1].min()-2), ymax)
    edges = [46] + CUTS + [-146]
    parts = list(segments(xy[:, 0]))
    for i, label in enumerate(LABELS):
        left, right = edges[i+1], edges[i]
        if i % 2 == 0:
            plan.axvspan(left, right, color="#eff5f8")
        if i < len(parts):
            part = parts[i]
            duration = elapsed[part][-1] - elapsed[part][0]
            length = np.linalg.norm(np.diff(xy[part], axis=0), axis=1).sum()
            plan.text((left+right)/2, ymax-4.3, f"{duration:.1f} s · {length:.1f} m",
                      ha="center", va="center", fontsize=8, color="#284b6c")
        plan.text((left+right)/2, ymax-1.7, f"{i+1}  {label}", ha="center", va="center")
    for p in boxes:
        plan.fill(*p.T, color="#34495e")
    plan.plot(*xy.T, color="#087f91", lw=2, label="实际航迹")
    plan.scatter(*xy[scan].T, color="#f39716", s=22, zorder=3, label="补扫")
    plan.scatter(*xy[gap.argmin()], marker="x", color="#c13650", s=80, zorder=4, label="最近点")
    plan.scatter(40, -10, marker="<", color="#284bab", s=85, zorder=5, label="起点")
    plan.scatter(-140, -10, marker="*", color="#179852", s=150, zorder=5, label="终点")
    plan.set_ylabel("北向 Y (m)")
    plan.set_xlabel("东向 X (m)")
    plan.legend(loc="lower left", ncol=5, fontsize=9)
    chart.plot(elapsed, gap, color="#087f91")
    chart.axhline(1.52, color="#c13650", ls="--", label="机体包络半径 1.52 m")
    chart.set_xlim(0, elapsed[-1])
    chart.set_ylim(bottom=0)
    chart.grid(alpha=.2)
    chart.legend(loc="upper right")
    chart.set_xlabel("水平导航时间 (s)")
    chart.set_ylabel("中心到最近障碍物 (m)")
    fig.suptitle("RexROV2    /    180 m 定深连续避障    ·    航行方向从右向左", fontsize=16)
    fig.savefig(output, dpi=160)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("record", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    with args.record.open() as stream:
        evaluate([json.loads(line) for line in stream], args.output)
