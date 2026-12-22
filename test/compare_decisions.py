"""Aggregate paired phase 7 trials. Refuse partial runs and mismatched inputs."""

import argparse
import json
from pathlib import Path
from statistics import median

from compare_study import mission, write

SCENES = ("gate", "funnel", "study_fork", "study_turn")
GROUPS = ("original", "candidate")
METHODS = ("baseline", "shared_astar", "hierarchical", "candidate")


def load(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def planner_rows(root):
    for noise in ("ideal", "spike"):
        expected = None
        methods = METHODS + (("one_branch", "recover") if noise == "ideal" else ())
        for method in methods:
            rows = load(root / f"{noise}-{method}.jsonl")
            keys = [(x["scene"], x["yaw"], x["shift"], x["spike_seed"]) for x in rows]
            if expected is None:
                expected = keys
            if keys != expected or len(set(keys)) != 24 or any(x["method"] != method for x in rows):
                raise ValueError(f"Unpaired trials: {noise} {method}")
            for scene in (*SCENES, "all"):
                subset = [x for x in rows if scene in ("all", x["scene"])]
                if len(subset) != (24 if scene == "all" else 6):
                    raise ValueError(f"Incomplete trials for {scene}")
                times = [x["time"] for x in subset if x["status"] == "reached"]
                yield dict(
                    noise=noise,
                    method=method,
                    scene=scene,
                    reached=len(times),
                    overlap=sum(x["status"] == "overlap" for x in subset),
                    timeout=sum(x["status"] == "timeout" for x in subset),
                    median_success_s=round(median(times), 2) if times else None,
                    min_gap=min(x["gap"] for x in subset),
                    turn_steps=sum(x["modes"].get("TURN", 0) for x in subset),
                    rescan_starts=sum(x["rescans"] for x in subset),
                )


def map_rows(root):
    for noise in ("clean", "burst", "spike"):
        samples = []
        seeds = [31] if noise == "clean" else [31, 47, 83]
        for seed in seeds:
            for group in GROUPS:
                rows = load(root / f"val-{noise}-{seed}-{group}.jsonl")
                if len(rows) != 2:
                    raise ValueError("Expected two trajectories")
                for scene, row in zip(SCENES[2:], rows):
                    ((path, scores),) = row.items()
                    if Path(path).stem != scene or Path(path).parent.name != group:
                        raise ValueError(f"Mislabeled input: {path}")
                    samples.append((scene, seed, scores))
        for scene in (*SCENES[2:], "all"):
            for method in samples[0][2]:
                scores = [s[method] for name, _, s in samples if scene in ("all", name)]
                totals = {
                    k: sum(s[k] for s in scores)
                    for k in ("surface", "clear", "tp", "fp", "unsafe", "covered")
                }
                n, m, tp, fp, unsafe, covered = totals.values()
                yield dict(
                    noise=noise,
                    method=method,
                    scene=scene,
                    **totals,
                    f1=round(2 * tp / (n + tp + fp), 5),
                    false_free=round(unsafe / n, 5),
                    coverage=round(covered / m, 5),
                    median_p95_ms=round(median(s["p95_ms"] for s in scores), 3),
                )


def plot(root):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from layouts import walls, summarize

    plt.rcParams["font.sans-serif"] = ["Noto Sans CJK JP", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), constrained_layout=True)
    fig.suptitle("定深二维避障    /    声呐回放、理想闭环与 Gazebo 实测", fontsize=17)
    for ax, scene, title in zip(axes[0], SCENES[2:], ("多分支叉路", "门后绕行")):
        boxes = list(walls(scene))
        for box in boxes:
            ax.fill(*box.T, color="#344762")
        for group, label, color, style in [
            ("original", "原版", "#d4881c", "-"),
            ("candidate", "联测版", "#087f91", "--"),
            ("peak", "近场修正", "#7749ac", "-"),
            ("repeat", "近场复跑", "#3d9651", "--"),
        ]:
            path = root / group / (scene + ".jsonl")
            if not path.exists():
                continue
            stats, xy, _, _ = summarize(load(path), boxes)
            status = f"{stats['time']:.1f} s" if stats["status"] == "arrived" else "超时"
            ax.plot(*xy.T, style, color=color, lw=2, label=f"{label}  {status}")
            if status == "超时":
                ax.scatter(*xy[-1], color=color, marker="x", s=55, zorder=5)
        ax.scatter(40, -10, c="#244bac", marker="<", s=70)
        ax.scatter(8, -10, c="#179852", marker="*", s=130)
        ax.set_title("Gazebo   ·   " + title + "   /   从右向左")
        ax.set_aspect("equal")
        ax.set(xlim=(4, 44), ylim=(-24, 3), xlabel="东向 X (m)", ylabel="北向 Y (m)")
        ax.legend(loc="upper left", fontsize=9)
    ax = axes[1, 0]
    maps = {r["method"]: r for r in map_rows(root) if r["scene"] == "all" and r["noise"] == "burst"}
    ax.set_title("成串漏检回放   ·   越靠左上越好")
    for key, label, color in [
        ("guard", "联测版", "#087f91"),
        ("v1", "原版", "#d4881c"),
        ("decay", "衰减 Log-Odds", "#344762"),
        ("guard_decay", "复用筛选的衰减 Log-Odds", "#7749ac"),
        ("frame", "单帧", "#808a93"),
    ]:
        x = 100 * maps[key]["false_free"]
        y = 100 * maps[key]["coverage"]
        ax.scatter(x, y, c=color, s=55)
        ax.annotate(
            label,
            (x, y),
            xytext=(5, -15 if key == "decay" else 6),
            textcoords="offset points",
            fontsize=9,
        )
    ax.set(xlim=(0, 30), ylim=(85, 102), xlabel="障碍表面误判自由率 (%)", ylabel="自由区覆盖率 (%)")
    ax.grid(alpha=0.2)
    ax = axes[1, 1]
    plan = {
        r["method"]: r for r in planner_rows(root) if r["scene"] == "all" and r["noise"] == "spike"
    }
    ax.set_title("随机虚警理想闭环   ·   每种方法 24 组")
    labels = ["静态记忆 A*", "共用建图 A*", "原版", "联测版"]
    offsets = [0] * 4
    for key, label, color in [
        ("reached", "到达", "#087f91"),
        ("timeout", "超时", "#db9a34"),
        ("overlap", "包络重叠", "#c34c53"),
    ]:
        n = [plan[m][key] for m in METHODS]
        ax.barh(labels, n, left=offsets, color=color, label=label, height=0.58)
        for i, val in enumerate(n):
            if val:
                ax.text(
                    offsets[i] + val / 2,
                    i,
                    str(val),
                    color="white",
                    ha="center",
                    va="center",
                    weight="bold",
                )
            offsets[i] += val
    ax.set(xlim=(0, 24), ylim=(-0.6, 4.3), xticks=range(0, 25, 4), xlabel="试验次数")
    ax.legend(loc="upper center", ncol=3, frameon=False)
    fig.savefig(root / "decisions.png", dpi=145)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--plot", action="store_true")
    args = parser.parse_args()
    root = args.directory
    write(root / "planning.csv", list(planner_rows(root)))
    write(root / "fusion.csv", list(map_rows(root)))
    paths = [root / group / f"{scene}.jsonl" for group in GROUPS for scene in SCENES[2:]]
    for group in ("peak", "repeat"):
        extra = root / group / "study_fork.jsonl"
        if extra.is_file():
            paths.append(extra)
    write(root / "navigation.csv", [mission(path) for path in paths])
    if args.plot:
        plot(root)
