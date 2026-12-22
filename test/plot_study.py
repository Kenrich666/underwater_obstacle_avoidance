"""Render held-out tracks and matched evidence replay results."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from layouts import summarize, walls

PALETTE = ["#167e98", "#d9770b"]


def plot(root, output):
    plt.rcParams["font.sans-serif"] = ["Noto Sans CJK JP", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig, axes = plt.subplots(2, 2, figsize=(11, 8), gridspec_kw={"height_ratios": [1.15, 1]})
    fig.subplots_adjust(left=0.08, right=0.96, bottom=0.1, top=0.9, hspace=0.4, wspace=0.25)
    fig.suptitle("定深避障   /   独立布局实测与同源声呐回放", fontsize=17)
    for ax, scene, name in zip(
        axes[0], ["study_bend", "study_pair"], ["交错弯道与出口柱", "错位双门"]
    ):
        polygons = list(walls(scene))
        for polygon in polygons:
            ax.fill(*polygon.T, color="#354553")
        for n, color, style in zip([1, 3], PALETTE, ["-", "--"]):
            path = root / f"holdout{n}" / (scene + ".jsonl")
            stats, xy, _, _ = summarize(
                list(map(json.loads, path.read_text().splitlines())), polygons
            )
            result = "到达" if stats["status"] == "arrived" else stats["status"]
            ax.plot(
                *xy.T,
                style,
                color=color,
                lw=2.3,
                label=f"{n} 次反证    {result}    {stats['time']:.1f} s",
            )
        ax.scatter([40, 8], [-10, -10], c=["#284bab", "#179852"], s=40, zorder=5)
        ax.set_title(name + "    ·    从右向左")
        ax.axis("equal")
        ax.set_xlim(5, 43)
        ax.set_ylim(-24, 5)
        ax.set_xlabel("东向 X (m)")
        ax.set_ylabel("北向 Y (m)")
        ax.legend(fontsize=9, loc="lower left")
    with (root / "maps.csv").open() as f:
        results = {(r["dataset"], r["method"]): r for r in csv.DictReader(f)}
    methods = ["frame", "odds", "decay", "v1", "confirm2", "confirm3"]
    labels = ["单帧", "Log-Odds", "衰减", "1 次", "2 次", "3 次"]
    for ax, metric, title in zip(
        axes[1],
        ["false_free", "fp"],
        ["可见障碍表面被判为自由的比例 (%)", "可见自由区被判为障碍的数量 (格次)"],
    ):
        x = np.arange(len(methods))
        for i, (suffix, label) in enumerate([("0", "原始输入"), (".3", "30% 概率置零")]):
            values = [float(results["holdout-" + suffix, m][metric]) for m in methods]
            ax.bar(
                x + (i - 0.5) * 0.38,
                np.array(values) * (100 if metric == "false_free" else 1),
                width=0.37,
                color=["#507ca6", "#8f6098"][i],
                label=label,
            )
        ax.set_xticks(x)
        ax.set_xticklabels(labels, fontsize=9)
        ax.set_title(title, fontsize=11)
        ax.legend(fontsize=9)
    fig.savefig(output, dpi=155)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    plot(args.directory, args.output)
