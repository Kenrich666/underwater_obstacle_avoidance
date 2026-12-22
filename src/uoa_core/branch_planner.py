"""Online adaptations of design sections 6-9, in world ENU coordinates."""

import math
import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree

from .guidance import _erase_loops
from .navigation import wrap


def branches(survey, state, xy, goal):
    """Use a pair of distance trees to score all reachable split intervals."""
    step = survey.step
    structural = state["P"] >= 0.7
    # Confirmed structures and strong short-time evidence both need a detour.
    blocked = structural | (state["R"] >= 0.55)
    blocked[[0, -1], :] = True
    blocked[:, [0, -1]] = True
    clearance = distance_transform_edt(~blocked) * step
    start = survey.cells(xy)
    half = 52
    base = start - half
    size = 2 * half + 1
    sl = np.s_[base[1] : base[1] + size, base[0] : base[0] + size]
    d = clearance[sl]
    free = d >= min(2.05, d[half, half])
    if d[half, half] < 1.75:
        return []
    target = goal - xy
    length = np.linalg.norm(target)
    if length < 1e-6:
        return []
    forward = target / length
    normal = np.array([-forward[1], forward[0]])
    # Penalize exposure, but allow unknown terminals for exploration.
    weight = 1 + 0.18 * state["U"][sl] + 0.45 * np.maximum(0.0, 4.2 - d)
    ids = np.arange(size * size).reshape(size, size)
    source = ids[half, half]
    rel = (np.stack(np.indices(ids.shape)[::-1], axis=-1) - half) * step
    world = rel.reshape(-1, 2) + survey.center + (start - survey.offset) * step
    rows = []
    cols = []
    weights = []
    for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
        f = np.roll(free, (-dy, -dx), axis=(0, 1)) & free
        if dy:
            f[-1, :] = False
        if dx:
            f[:, -1 if dx > 0 else 0] = False
        if dx and dy:
            f &= np.roll(free, -dx, axis=1) & np.roll(free, -dy, axis=0)
        i = ids[f]
        j = i + dy * size + dx
        rows.extend([i, j])
        cols.extend([j, i])
        cost = (weight.flat[i] + weight.flat[j]) * (step * 0.5 * math.hypot(dx, dy))
        weights.extend([cost, cost])
    sink = ids.size
    g = survey.cells(goal) - base
    if np.all((g >= 0) & (g < size)):
        if not free[g[1], g[0]]:
            return []
        ends = np.array([ids[g[1], g[0]]])
    else:
        ends = ids[free & (np.max(abs(rel), axis=2) >= half * step)]
    if not ends.size:
        return []
    # Directed links prevent a shortcut between different boundary terminals.
    rows.append(np.full(ends.size, sink))
    cols.append(ends)
    weights.append(1.65 * np.linalg.norm(world[ends] - goal, axis=1) + 0.01)
    graph = coo_matrix(
        (np.concatenate(weights), (np.concatenate(rows), np.concatenate(cols))),
        shape=(sink + 1, sink + 1),
    ).tocsr()
    dist, pred = dijkstra(graph, indices=[source, sink], return_predecessors=True)
    through = dist.sum(axis=0)
    if not np.isfinite(through[source]):
        return []
    # Take a target-normal section through each blocked run on the goal ray.
    cuts = np.arange(1.0, min(12.0, length), step)
    cross = np.arange(-11.0, 11.01, step)
    samples = xy + cuts[:, None, None] * forward + cross[None, :, None] * normal
    index = survey.cells(samples) - base
    inside = np.all((index >= 0) & (index < size), axis=2)
    ii, jj = index.clip(0, size - 1).transpose(2, 0, 1)
    scores = through[ids[jj, ii]]
    valid = inside & np.isfinite(scores)
    mid = len(cross) // 2
    stop = np.flatnonzero(~valid[:, mid])
    candidates = [(source, None)]
    if len(stop):
        for group in np.split(stop, np.where(np.diff(stop) > 1)[0] + 1)[:3]:
            a = group[len(group) // 2]
            splits = np.flatnonzero(np.diff(np.r_[False, valid[a], False])).reshape(-1, 2)
            for lo, hi in splits:
                # Prefer the least-cost crossing with side clearance, not the
                # midpoint of an arbitrarily long open interval.
                k = lo + np.argmin(scores[a, lo:hi])
                candidates.append((ids[jj[a, k], ii[a, k]], samples[a, [lo, hi - 1]].tolist()))

    def trace(i, tree, last):
        out = []
        while i != last:
            out.append(i)
            i = tree[i]
        return out

    results = []
    for i, entrance in candidates:
        order = _erase_loops(
            [source] + trace(i, pred[0], source)[::-1][:-1] + trace(i, pred[1], sink)
        )
        if i not in order:
            continue
        path = world[list(order)]
        path[0] = xy
        if len(ends) == 1 and np.linalg.norm(path[-1] - goal) < step:
            path[-1] = goal
        if len(path) < 2:
            continue
        if any(np.max(cKDTree(b["path"]).query(path)[0]) < 0.65 for b in results):
            continue
        results.append(
            dict(path=path, entrance=entrance, extra=float(through[i] - through[source]))
        )
    return sorted(results, key=lambda b: b["extra"])[:4]


def channel(survey, path, unsafe):
    """Contiguous disks in center space. Reject at the first unsupported disk."""
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
    offsets = np.linspace(0, min(6.0, s[-1]), 1 + math.ceil(min(6.0, s[-1]) / 0.10))
    centers = np.column_stack([np.interp(offsets, s, col) for col in path.T])
    distances, indices = unsafe.query(centers)
    radii = 0.95 * np.minimum(1.5, distances - survey.radius - survey.step / math.sqrt(2))
    end = np.flatnonzero(radii < 0.055)
    n = end[0] if len(end) else len(radii)
    return (
        centers[:n],
        radii[:n],
        float(offsets[max(0, n - 1)]),
        int(indices[n]) if len(end) else None,
    )


def trajectories(xy, yaw, v, w, cruise, steer):
    """Batch integrate target pairs and delayed stops at several trigger times."""
    turns = np.unique(np.clip([-0.42, -0.2, -0.08, 0.0, 0.08, 0.2, 0.42, steer], -0.42, 0.42))
    speeds = np.array([cruise, 0.62 * cruise, 0.32 * cruise])
    controls = np.array(np.meshgrid(speeds, turns)).reshape(2, -1).T
    # First column includes the entire nominal arc then a full stopping tail.
    trigger = np.array([1.2, 0.9, 0.6, 0.3, 0.0])
    t = np.arange(28) * 0.1
    delay = 0.3
    brake_index = np.rint((trigger + delay) / 0.1).astype(int)
    stop = np.arange(len(t))[None, None, :] >= brake_index[None, :, None]

    def ramp(initial, targets, rate, brake):
        targets = targets[:, None, None]
        nominal = initial + np.clip(targets - initial, -rate * t, rate * t)
        activated = nominal[:, 0, brake_index][:, :, None]
        change = brake * np.maximum(0, t - trigger[:, None] - delay)
        after = activated - np.clip(activated, -change, change)
        return np.where(stop, after, nominal)

    speed = ramp(max(0.0, v), controls[:, 0], 1.1, 0.85)
    rate = ramp(w, controls[:, 1], 1.6, 1.6)
    direction = yaw + np.cumsum((rate[:, :, 1:] + rate[:, :, :-1]) * 0.05, axis=2)
    step = (speed[:, :, 1:] + speed[:, :, :-1]) * 0.05
    points = xy + np.cumsum(
        step[:, :, :, None] * np.stack([np.cos(direction), np.sin(direction)], axis=-1), axis=2
    )
    return controls, points, direction[:, 0, 11]


def scan_view(xy, yaw, path, unknown):
    """Aim at unsupported cells in the next 4 m of the current footprint tube."""
    if not len(unknown):
        return None
    head = path[np.linalg.norm(path - xy, axis=1) < 4.0]
    gap, idx = cKDTree(head).query(unknown)
    focus = unknown[gap < 1.9]
    if not len(focus):
        return None
    vectors = focus - xy
    offsets = np.linspace(-math.pi, math.pi, 37)
    axis = np.stack([np.cos(yaw + offsets), np.sin(yaw + offsets)], axis=0)
    # Account for the 1.3 m fore-aft displacement of the transducer.
    forward = vectors @ axis - 1.3
    side = vectors @ np.stack([-axis[1], axis[0]])
    visible = (forward > 0.4) & (abs(side) < 0.85 * forward)
    gain = visible.T @ (1.0 / (1.0 + idx[gap < 1.9]))
    if gain.max() <= 0:
        return None
    i = np.argmax(gain / (1.0 + 0.25 * abs(offsets)))
    return wrap(yaw + offsets[i]), focus[visible[:, i]]


class BranchPlanner:
    def __init__(self, *, max_branches=4, enable_scan=True, recover=False):
        self.recover = recover
        self.max_branches = max_branches
        self.enable_scan = enable_scan
        self.path = []
        self.candidates = []
        self.report = {}
        self.previous = None
        self.map_masks = None
        self.scan = None
        self.trials = 0
        self.anchor = None

    def update_scan(self, survey, unknown, yaw, now):
        if self.scan is None:
            return None
        target, focus, started = self.scan
        delta = wrap(target - yaw)
        cells = survey.cells(focus)
        if np.any((cells < 0) | (cells >= survey.size)):
            self.scan = None
            return None
        x, y = cells.T
        remaining = int(unknown[y, x].sum())
        self.report["scan"] = dict(
            target=target, expected=len(focus), observed=len(focus) - remaining, attempt=self.trials
        )
        if now - started < 9.0 and remaining > 0:
            if abs(delta) > 0.07:
                return 0.0, float(np.clip(1.7 * delta, -0.42, 0.42)), "SCAN"
            if survey.core.stamp < self.aligned + 0.25:
                return 0.0, 0.0, "SCAN"
        self.scan = None
        return None

    def decide(self, survey, now, xy, goal, yaw, v, w, cruise):
        self.path = []
        self.candidates = []
        if (
            survey.core is None
            or survey.core.stamp is None
            or not 0 <= now - survey.core.stamp <= 0.5
        ):
            self.report = {}
            return 0.0, 0.0, "WAIT_SONAR"
        if abs(v) > 1.1 or abs(w) > 0.65:
            self.report = {"reason": "OUTSIDE_ROLLOUT_MODEL"}
            return 0.0, 0.0, "BRAKE"
        state = survey.core.evaluate(now, xy)
        # Require the whole swept area to remain observed/free through the
        # longest prediction and stop, including the launch blind-ring prior.
        age = math.exp(-3.0 / survey.core.observation_lifetime)
        unknown = (state["F"] * age < 0.5) | (state["O"] * age <= 0.25)
        hazard = (state["P"] >= 0.7) | (state["R"] >= 0.55)
        invalid = unknown | hazard
        self.map_masks = (survey.center.copy(), unknown, hazard)
        invalid[[0, -1], :] = True
        invalid[:, [0, -1]] = True
        points = survey.coordinates(invalid)
        # Outside a 10 m disk no point can restrict this 6 m prefix.
        local = np.sum((points - xy) ** 2, axis=1) < 100
        unsafe = cKDTree(points[local])
        risks = hazard[invalid][local]
        self.report = dict(
            stamp=now,
            pings=survey.accepted,
            persistent=int((state["P"] >= 0.7).sum()),
            free=int((~unknown).sum()),
            branches=[],
            selected=None,
        )
        if unsafe.query(xy)[0] < survey.radius + 0.18:
            return 0.0, 0.0, "FOOTPRINT"
        if self.anchor is None or np.linalg.norm(xy - self.anchor) > 0.9:
            self.trials = 0
            self.anchor = xy.copy()
        if self.scan is not None and abs(wrap(self.scan[0] - yaw)) > 0.07:
            self.aligned = now
        scanning = self.update_scan(survey, unknown, yaw, now)
        if scanning:
            return scanning
        options = []
        choices = branches(survey, state, xy, np.array(goal))[: self.max_branches]
        for rank, b in enumerate(choices):
            centers, radii, length, limit = channel(survey, b["path"], unsafe)
            self.candidates.append((b["path"], centers, radii))
            cut = "CLEAR" if limit is None else ("HAZARD" if risks[limit] else "UNKNOWN")
            detail = dict(extra=b["extra"], length=length, cut=cut, entry=b["entrance"], passed=0)
            self.report["branches"].append(detail)
            if len(centers) < 2:
                continue
            look = centers[min(len(centers) - 1, 30)] - xy
            error = wrap(math.atan2(look[1], look[0]) - yaw)
            detail["heading_error"] = error
            # Penalize a large jump from the previously committed geometry.
            switch = (
                0.0 if self.previous is None else min(1.0, self.previous.query(xy + look)[0] / 2)
            )
            score = (
                0.11 * b["extra"] + 0.35 * switch + 0.28 * abs(error) + 0.45 * max(0, 2.0 - length)
            )
            dist = np.linalg.norm(goal - xy)
            if length < 0.55 and dist > 0.75:
                continue
            if abs(error) > 0.62:
                options.append(
                    (score + 0.4, rank, 0.0, float(np.clip(error, -0.42, 0.42)), "TURN", b)
                )
                continue
            target = min(cruise, 0.85 * dist, 0.35 + 0.5 * radii[0])
            controls, paths, end_yaw = trajectories(xy, yaw, v, w, target, 1.25 * error)
            # The first 4 m suffice for every predicted motion in this model.
            tree = cKDTree(centers)
            gap, idx = tree.query(paths.reshape(-1, 2))
            slack = (radii[idx] - gap).reshape(paths.shape[:-1])
            passed = slack.min(axis=(1, 2)) > 0.045
            detail["passed"] = int(passed.sum())
            if not passed.any():
                detail["rollout_blocked"] = True
                continue
            dev = gap.reshape(paths.shape[:-1])[:, 0, 11]
            heading = np.abs(
                np.arctan2(np.sin(yaw + error - end_yaw), np.cos(yaw + error - end_yaw))
            )
            costs = (
                score
                + 1.25 * heading
                + 0.45 * dev
                - 0.68 * controls[:, 0]
                + 0.12 * abs(controls[:, 1] - w)
            )
            k = np.argmin(np.where(passed, costs, np.inf))
            detail.update(
                trajectory=paths[k, 0, :12:3].tolist(),
                slack=float(slack[k].min()),
                stop=paths[k, 0, -1].tolist(),
            )
            options.append((costs[k], rank, *controls[k], "TRACK", b))
        # A newly discovered gap in coverage should trigger observation before
        # we abandon the approach and turn back through a distant entrance.
        if self.enable_scan and choices and self.trials < 5:
            primary = self.report["branches"][0]
            short = primary["cut"] == "UNKNOWN" and primary["length"] < 1.1
            forward = any(
                item[4] == "TRACK" and self.report["branches"][item[1]]["length"] >= 1.1
                for item in options
            )
            # A turn to a different branch isn't an executable escape.
            # Even a long chain of disks can pinch on its flank where
            # visibility is missing, despite a clear centerline.
            stalled = (
                self.recover
                and primary.get("rollout_blocked")
                and not any(item[4] == "TRACK" for item in options)
            )
            if not options or stalled or (self.trials < 3 and short and not forward):
                view = scan_view(xy, yaw, choices[0]["path"], unsafe.data[~risks])
                if view:
                    if stalled:
                        self.report["reason"] = "RESCAN_FLANK"
                    if abs(v) > 0.08:
                        return 0.0, 0.0, "BRAKE"
                    self.scan = (*view, now)
                    self.aligned = now
                    self.trials += 1
                    return self.update_scan(survey, unknown, yaw, now)
        if options:
            _, rank, linear, turn, mode, b = min(options, key=lambda item: item[:2])
            self.path = b["path"]
            self.previous = cKDTree(self.path)
            self.report["selected"] = rank
            if mode == "TURN" and abs(v) > 0.08:
                return 0.0, 0.0, "BRAKE"
            return float(linear), float(turn), mode
        if abs(v) > 0.08:
            return 0.0, 0.0, "BRAKE"
        return 0.0, 0.0, "BLOCKED"
