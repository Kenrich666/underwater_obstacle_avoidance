"""Planar navigation for the static, depth-spanning Gazebo obstacle course."""

import heapq
import math

import numpy as np
from scipy.ndimage import label


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def sonar_hits(image, ranges, angles, origin, rotation, *, near_peak=False):
    """NPS ray image is range-major. The plugin reverses the GPU ray columns."""
    if (
        len(ranges) < 2
        or image.shape != (len(ranges), 512)
        or angles.shape != (512,)
        or not np.isfinite(ranges).all()
        or not np.isfinite(angles).all()
        or not np.all(np.diff(ranges) > 0)
        or ranges[-1] < 8
        or not np.allclose(angles, np.linspace(-math.pi / 4, math.pi / 4, 512), atol=0.003)
    ):
        raise ValueError("unexpected NPS ray geometry")
    # Single-bin peaks on the simulated walls are common even at normal incidence.
    valid = (image >= 35) & (ranges[:, None] >= 0.35)
    columns = np.flatnonzero(valid.any(axis=0))
    r = ranges[valid[:, columns].argmax(axis=0)]
    if near_peak and len(columns):
        # In the NPS near field a clipped return can have a wide skirt.
        # Only replace a broad return with the first saturated sample.
        # Free rays must still end at the original, earlier threshold.
        near = (ranges >= 0.35) & (ranges < 1.5)
        bins = image[near][:, columns]
        if len(bins):
            broad = (bins >= 35).sum(axis=0) * np.median(np.diff(ranges)) >= 0.4
            clipped = bins.max(axis=0) == 255
            replace = broad & clipped
            r[replace] = ranges[near][bins[:, replace].argmax(axis=0)]
    a = angles[columns]
    rays = np.column_stack((np.cos(a), -np.sin(a), np.zeros_like(a)))
    return np.asarray(origin)[:2] + (rays @ rotation[:2].T) * r[:, None]


class CourseMap:
    """Sparse static hit memory, with an inflated cost grid for upper-level A*."""

    step = 0.25
    size = 801
    offset = size // 2

    def __init__(self):
        self.hits = np.zeros((self.size, self.size), bool)
        # Incremental, truncated distance field. Every added cell only changes
        # costs in a 4.5 m neighborhood, even on a long mission.
        border = np.minimum(np.arange(self.size), np.arange(self.size)[::-1])
        self.distance = np.minimum(border[:, None], border[None, :]) * self.step
        self.distance.clip(max=4.5, out=self.distance)
        self.pad = math.ceil(4.5 / self.step)
        a = np.arange(-self.pad, self.pad + 1) * self.step
        self.kernel = np.hypot(a[:, None], a[None, :])

    def cells(self, xy):
        return np.rint(np.asarray(xy) / self.step).astype(int) + self.offset

    def observe(self, points):
        x, y = self.cells(points).T
        inside = (x >= 0) & (y >= 0) & (x < self.size) & (y < self.size)
        x, y = x[inside], y[inside]
        new = ~self.hits[y, x]
        for i, j in set(zip(x[new], y[new])):
            self.hits[j, i] = True
            left, top = max(0, i - self.pad), max(0, j - self.pad)
            patch = self.distance[top : j + self.pad + 1, left : i + self.pad + 1]
            u, v = left - i + self.pad, top - j + self.pad
            np.minimum(
                patch, self.kernel[v : v + patch.shape[0], u : u + patch.shape[1]], out=patch
            )

    def clearance(self, points):
        x, y = self.cells(points).T
        return self.distance[y.clip(0, self.size - 1), x.clip(0, self.size - 1)]

    def route(self, start, goal):
        """Unknown is searchable. Execution separately requires live forward sonar."""
        sx, sy = self.cells(start).tolist()
        gx, gy = self.cells(goal).tolist()
        if min(sx, sy, gx, gy) < 1 or max(sx, sy, gx, gy) >= self.size - 1:
            return []
        d = self.distance
        if min(d[sy, sx], d[gy, gx]) < 2.0:
            return []
        radius = min(2.05, d[sy, sx], d[gy, gx])
        straight = np.linspace(start, goal, int(math.dist(start, goal) / 0.2) + 2)
        if self.clearance(straight).min() >= 3.5:
            return [start, goal]
        cost = 1 + 0.45 * np.maximum(0, 4.5 - d)
        free = d >= radius
        regions, _ = label(free)
        if regions[sy, sx] != regions[gy, gx]:
            return []
        line_length = max(1, math.hypot(gx - sx, gy - sy))
        closed = set()
        start_cell = (int(sx), int(sy))
        queue = [(0.0, 0.0, start_cell)]
        costs = {start_cell: 0.0}
        parent = {}
        while queue:
            _, g, cell = heapq.heappop(queue)
            if cell in closed:
                continue
            closed.add(cell)
            if cell == (gx, gy):
                path = [goal]
                while cell != start_cell:
                    cell = parent[cell]
                    if cell != start_cell:
                        path.append((np.array(cell) - self.offset) * self.step)
                return [start] + path[::-1]
            x, y = cell
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                i, j = x + dx, y + dy
                if (i, j) in closed or not free[j, i] or not free[y, i] or not free[j, x]:
                    continue
                candidate = g + float(cost[j, i]) * (math.sqrt(2) if dx and dy else 1.0)
                if candidate >= costs.get((i, j), math.inf):
                    continue
                costs[i, j] = candidate
                parent[i, j] = cell
                priority = (
                    candidate
                    + 1.25 * math.hypot(gx - i, gy - j)
                    + 0.12 * abs((gx - sx) * (j - sy) - (gy - sy) * (i - sx)) / line_length
                )
                heapq.heappush(queue, (priority, candidate, (i, j)))
        return []


def follow(grid, path, xy, yaw, speed, sonar_heading, cruise):
    """Track a visible lookahead point. Check the turn plus braking distance."""
    delta = np.asarray(path[1:]) - xy
    length = np.hypot(*delta.T)
    look = np.flatnonzero(length <= 5.0)
    index = look[-1] if len(look) else 0
    # Shorten lookahead near corners while retaining enough steering baseline.
    if len(look):
        threshold = min(2.8, grid.clearance(xy) - 0.08)
        while (
            index > 0
            and length[index] > 1.2
            and grid.clearance(np.linspace(xy, path[index + 1], 24)).min() < threshold
        ):
            index -= 1
    error = wrap(math.atan2(*delta[index][::-1]) - yaw)
    turn = float(np.clip(1.3 * error, -0.42, 0.42))
    if abs(error) > 0.65 or abs(wrap(yaw - sonar_heading)) > 0.25:
        return 0.0, turn, "TURN"
    desired = min(cruise, 0.85 * length[-1]) * math.cos(error) ** 3
    desired = min(desired, 0.32 + 0.50 * max(0.0, grid.clearance(xy) - 2.1))
    for v in (desired, desired * 0.5):
        # Check the first second, response lag and braking with 0.8 m/s².
        bound = max(v, abs(speed))
        distance = bound * 1.45 + bound**2 / 1.6
        s = np.linspace(0.0, distance, 24)
        heading = yaw + 0.5 * turn * np.minimum(s / max(bound, 0.01), 1.0)
        points = xy + np.column_stack((s * np.cos(heading), s * np.sin(heading)))
        if grid.clearance(points).min() >= 1.82:
            return v, turn, "TRACK"
    return 0.0, turn, "BRAKE"
