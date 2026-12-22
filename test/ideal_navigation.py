"""Deterministic planar diagnostic. No Gazebo hydrodynamics or direct world access by planners."""

import argparse
import json
import math
from collections import Counter

import numpy as np
from scipy.spatial import cKDTree

from layouts import NAMES, LIMIT, distances, walls
from sonar_truth import ray_ranges
from replay_maps import spike
from uoa_core.branch_planner import BranchPlanner
from uoa_core.navigation import CourseMap, follow, sonar_hits, wrap
from uoa_core.research_map import Survey

DT = 0.2
GOAL = np.array([8.0, -10.0])
ANGLES = np.linspace(-np.pi / 4, np.pi / 4, 512)
RANGES = np.linspace(0, 10, 401)
METHODS = ["hierarchical", "one_branch", "no_scan", "baseline", "apf", "dwa"]


def ping(boxes, xy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    origin = np.r_[xy + 1.3 * np.array([c, s]), -75.4]
    rot = np.array([[c, s, 0], [s, -c, 0], [0, 0, -1.0]])
    rays = np.stack((np.cos(ANGLES + yaw), np.sin(ANGLES + yaw)), axis=1)
    r = ray_ranges(boxes, origin[:2], rays)
    ok = (r >= 0.35) & (r <= 10.0)
    image = np.zeros((401, 512), np.uint8)
    image[np.rint(r[ok] / 0.025).astype(int), np.flatnonzero(ok)] = 255
    return image, RANGES, ANGLES, origin, rot


def local_reference(method, xy, yaw, v, w, obstacles):
    """Simple APF and dynamic-window controls using the same observed risks."""
    tree = cKDTree(obstacles) if len(obstacles) else None
    delta = GOAL - xy
    distance = np.linalg.norm(delta)
    if method == "apf":
        force = delta / distance
        if tree:
            gap, i = tree.query(xy, k=1)
            d = max(0.05, gap - 1.7)
            if d < 4.0:
                force += (xy - obstacles[i]) / max(gap, 0.01) * 8 * (1 / d - 1 / 4) / d**2
        error = wrap(math.atan2(force[1], force[0]) - yaw)
        speed = min(0.95, distance) * max(0.0, math.cos(error)) ** 3
        return speed, np.clip(1.3 * error, -0.42, 0.42), "APF"
    speeds = np.linspace(max(0.0, v - 1.1 * DT), min(0.95, v + 1.1 * DT), 5)
    turns = np.linspace(max(-0.42, w - 1.6 * DT), min(0.42, w + 1.6 * DT), 9)
    u, rate = (a.ravel() for a in np.meshgrid(speeds, turns))
    t = np.arange(0.1, 2.51, 0.1)
    direction = yaw + rate[:, None] * t
    path = xy + 0.1 * u[:, None, None] * np.cumsum(
        np.stack((np.cos(direction), np.sin(direction)), axis=-1), axis=1
    )
    gap = tree.query(path)[0].min(axis=1) if tree else np.full(len(u), np.inf)
    to_goal = GOAL - path[:, -1]
    align = np.cos(np.arctan2(to_goal[:, 1], to_goal[:, 0]) - direction[:, -1])
    score = -np.linalg.norm(to_goal, axis=1) + 0.8 * align + 0.2 * u + 0.35 * np.minimum(gap, 4)
    valid = gap > 1.7 + u**2 / (2 * 0.85)
    if not valid.any():
        return 0.0, 0.0, "BRAKE"
    i = np.argmax(np.where(valid, score, -np.inf))
    return u[i], rate[i], "DWA"


def trial(scene, method, boxes=None, *, yaw=3.2, shift=0.0, spike_seed=None):
    rng = np.random.RandomState(spike_seed) if spike_seed is not None else None
    rescans = 0
    if boxes is None:
        boxes = [box + [0, shift] for box in walls(scene)]
    initial_yaw = yaw
    xy, v, w = np.array([40.0, -10.0]), 0.0, 0.0
    modes = Counter()
    survey = Survey(-76, guard_returns=method in ("candidate", "shared_astar"))
    planner = BranchPlanner(
        recover=method in ("recover", "candidate"),
        max_branches=1 if method == "one_branch" else 4,
        enable_scan=method != "no_scan",
    )
    baseline = CourseMap() if method in ("baseline", "shared_astar") else None
    previous_risks = None
    length, closest = 0.0, math.inf
    for k in range(int(LIMIT / DT) + 1):
        now = DT * k
        gap = min((distances(xy[None], b)[0] for b in boxes), default=math.inf)
        closest = min(gap, closest)
        error = np.linalg.norm(GOAL - xy)
        if closest <= survey.radius or error <= 0.6 or now >= LIMIT:
            break
        frame = ping(boxes, xy, yaw)
        if rng is not None:
            frame = (spike(frame[0], frame[1], rng), *frame[1:])
        if method != "baseline":
            survey.observe(now, xy, *frame)
        if method in ("apf", "dwa", "shared_astar"):
            state = survey.core.evaluate(now, xy)
            points = survey.coordinates((state["P"] >= 0.7) | (state["R"] >= 0.55))
        if baseline is not None:
            if method == "baseline":
                baseline.observe(sonar_hits(*frame))
            elif not np.array_equal(previous_risks, points):
                # Rebuild from current risks so expired evidence also leaves A*.
                baseline = CourseMap()
                baseline.observe(points)
                previous_risks = points
            route = baseline.route(xy, GOAL)
            u, rate, mode = (
                follow(baseline, route, xy, yaw, v, yaw, 0.95) if route else (0.0, 0.0, "NO_ROUTE")
            )
        elif method in ("apf", "dwa"):
            u, rate, mode = local_reference(method, xy, yaw, v, w, points)
        else:
            u, rate, mode = planner.decide(survey, now, xy, GOAL, yaw, v, w, 0.95)
            rescans += int(mode == "SCAN" and planner.report.get("reason") == "RESCAN_FLANK")
        modes[mode] += 1
        v += np.clip(u - v, -1.1 * DT, 1.1 * DT)
        w += np.clip(rate - w, -1.6 * DT, 1.6 * DT)
        yaw = wrap(yaw + w * DT)
        xy += DT * v * np.array([math.cos(yaw), math.sin(yaw)])
        length += DT * v
    status = "overlap" if closest <= survey.radius else ("reached" if error <= 0.6 else "timeout")
    return dict(
        scene=scene,
        yaw=initial_yaw,
        shift=shift,
        method=method,
        status=status,
        time=round(now, 2),
        error=round(error, 3),
        length=round(length, 3),
        modes=modes,
        spike_seed=spike_seed,
        rescans=rescans,
        withheld=survey.guarded,
        gap=round(closest, 3) if boxes else None,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scenes",
        nargs="+",
        choices=list(NAMES) + ["study_fork", "study_turn", "study_pair", "study_bend"],
        default=["gate", "funnel"],
    )
    parser.add_argument(
        "--methods",
        nargs="+",
        choices=METHODS + ["recover", "candidate", "shared_astar"],
        default=METHODS,
    )
    parser.add_argument(
        "--perturb",
        type=int,
        default=0,
        help="paired geometry and initial heading perturbations per scene",
    )
    parser.add_argument("--seed", type=int, default=261222)
    parser.add_argument("--spike", action="store_true")
    args = parser.parse_args()
    rng = np.random.RandomState(args.seed)
    index = 0
    for scene in args.scenes:
        conditions = (
            [(3.2, 0.0)]
            if not args.perturb
            else [
                (round(rng.uniform(2.95, 3.45), 3), round(rng.uniform(-1.25, 1.25), 3))
                for _ in range(args.perturb)
            ]
        )
        for yaw, shift in conditions:
            index += 1
            for method in args.methods:
                print(
                    json.dumps(
                        trial(
                            scene,
                            method,
                            yaw=yaw,
                            shift=shift,
                            spike_seed=args.seed + index if args.spike else None,
                        )
                    ),
                    flush=True,
                )
