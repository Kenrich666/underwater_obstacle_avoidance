"""Rolling ENU evidence grid for the NPS simulated depth-spanning walls."""

import numpy as np
from scipy.ndimage import minimum_filter1d

from .evidence_map import EvidenceMap
from .semantic_mapping import FrameEvidence, Grid
from .navigation import sonar_hits


class Survey:
    step = 0.25
    size = 161
    radius = 1.52

    def __init__(self, depth, *, clear_after=1, guard_returns=False, near_peak=False):
        self.near_peak = near_peak
        self.guard_returns = guard_returns
        self.guarded = 0
        self.clear_after = clear_after
        self.depth = depth
        self.core = None
        self.hits = np.zeros((self.size, self.size), bool)
        self.offset = self.size // 2
        self.center = np.zeros(2)
        self.axis = (np.arange(self.size) - self.offset) * self.step
        self.accepted = 0

    def cells(self, points):
        return np.rint((np.asarray(points) - self.center) / self.step).astype(int) + self.offset

    def coordinates(self, mask):
        return self.center + (np.argwhere(mask)[:, ::-1] - self.offset) * self.step

    def move(self, xy):
        center = np.round(np.asarray(xy) / self.step) * self.step
        dx, dy = np.rint((center - self.center) / self.step).astype(int)
        if self.core is not None and max(abs(dx), abs(dy)) < 10:
            return
        self.center = center
        x, y = center - self.step * self.size / 2
        grid = Grid(x, y, self.step, self.size, self.size, self.depth - 0.8, self.depth + 0.8)
        if self.core is None:
            self.core = EvidenceMap(
                grid, 0.19, self.radius, observation_lifetime=180.0, clear_after=self.clear_after
            )
            # Explicit spawn assumption for the blind ring at the transducer.
            prior = np.hypot(self.axis[:, None], self.axis[None, :]) <= 2.35
            self.core.f[prior] = self.core.o[prior] = 1.0
            return

        def shift(a, fill=0):
            b = np.roll(a, (-dy, -dx), axis=(0, 1))
            if dy:
                b[slice(-dy, None) if dy > 0 else slice(None, -dy), :] = fill
            if dx:
                b[:, slice(-dx, None) if dx > 0 else slice(None, -dx)] = fill
            return b

        m = self.core
        m.grid = grid
        for key in (
            "s",
            "p",
            "f",
            "o",
            "c",
            "counter",
            "last_counter",
            "last_hit",
            "last_continuous_hit",
        ):
            setattr(m, key, shift(getattr(m, key), -np.inf if key.startswith("last") else 0))
        m.history = [(t, p, shift(a)) for t, p, a in m.history]

    def observe(self, stamp, xy, image, ranges, angles, origin, rot):
        if self.core is not None and self.core.stamp is not None and stamp - self.core.stamp < 0.15:
            return False
        observation = self.project(xy, image, ranges, angles, origin, rot)
        self.fuse(stamp, observation, origin[:2])
        self.hits = (self.core.p >= 0.7) | (self.core.s >= 0.4)
        self.accepted += 1
        return True

    def fuse(self, stamp, observation, sensor_xy):
        """Withhold suspect free evidence, never the current hits.

        A nearly empty ping that would erase multiple recently hit cells
        is weak counter-evidence. Limit this to ten nominal ping intervals
        since those hits, so normal empty water and isolated spikes clear.
        """
        core = self.core
        guarded = False
        if self.guard_returns and np.count_nonzero(observation.hit) < 2:
            recent = core.last_hit >= stamp - 10 * core.ts
            contradicted = observation.free & recent & ((core.s >= 0.4) | (core.p >= 0.7))
            if np.count_nonzero(contradicted) >= 2:
                observation = FrameEvidence(
                    observation.hit,
                    np.zeros_like(observation.free),
                    observation.bins,
                    observation.timings_ms,
                    observation.continuous_hit,
                )
                guarded = True
        core.update(stamp, observation, sensor_xy)
        self.guarded += int(guarded)
        return observation

    def project(self, xy, image, ranges, angles, origin, rot):
        """Align the window and return the same binary inputs for each fusion rule."""
        points = sonar_hits(image, ranges, angles, origin, rot, near_peak=self.near_peak)
        if (
            not np.isfinite(origin).all()
            or abs(rot[2, 0]) > 0.15
            or abs(origin[2] - self.depth) > 1.1
        ):
            raise ValueError("sonar outside planar operating band")
        if np.linalg.norm(np.asarray(origin[:2]) - xy) > 2.5 or ranges[-1] > 16.0:
            raise ValueError("sonar outside rolling window")
        self.move(xy)
        hit = np.zeros_like(self.hits)
        i, j = self.cells(points).T
        inside = (i >= 0) & (i < self.size) & (j >= 0) & (j < self.size)
        hit[j[inside], i[inside]] = True
        # In this simulator only, a completed ray with no return contributes
        # free evidence out to 8.5 m. Never integrate behind a first peak.
        active = (image >= 35) & (ranges[:, None] >= 0.35)
        limits = np.where(active.any(axis=0), ranges[active.argmax(axis=0)], np.inf)
        limits = minimum_filter1d(limits, size=13, mode="nearest")
        x = self.axis[None, :] + self.center[0] - origin[0]
        y = self.axis[:, None] + self.center[1] - origin[1]
        r = np.hypot(x, y)
        az = np.arctan2(-rot[0, 1] * x - rot[1, 1] * y, rot[0, 0] * x + rot[1, 0] * y)
        beams = np.clip(
            np.rint((az - angles[0]) * 511 / (angles[-1] - angles[0])).astype(int), 0, 511
        )
        end = limits[beams]
        free = (
            (abs(az) < 0.76)
            & (r > 0.4)
            & (r < np.minimum(8.5, ranges[-1] - 0.3))
            & (r < end - 0.15)
            & ~hit
        )
        return FrameEvidence(hit, free, None, {})
