"""Reference section 5 recurrence for binary, independent ping evidence."""
import math

import numpy as np


class EvidenceMap:
    """Use the design's section 13 reference gains and thresholds."""

    def __init__(self, grid, ping_interval, radius, *, observation_lifetime=None, clear_after=1):
        if not (math.isfinite(ping_interval) and ping_interval > 0 and
                math.isfinite(radius) and radius >= 2 * grid.step):
            raise ValueError('INVALID_MAP_SCALE')
        if clear_after not in (1, 2, 3):
            raise ValueError("INVALID_CLEAR_COUNT")
        self.clear_after = clear_after
        self.grid = grid
        self.ts = ping_interval
        self.radius = radius
        self.observation_lifetime = 120*ping_interval if observation_lifetime is None else observation_lifetime
        if not math.isfinite(self.observation_lifetime) or self.observation_lifetime <= 0:
            raise ValueError('INVALID_OBSERVATION_LIFETIME')
        shape = (grid.height, grid.width)
        self.s, self.p, self.f, self.o, self.c = np.zeros((5,) + shape)
        self.last_hit = np.full(shape, -np.inf)
        self.last_continuous_hit = np.full(shape, -np.inf)
        self.last_counter = np.full(shape, -np.inf)
        self.counter = np.zeros(shape, dtype=int)
        self.history = []
        self.stamp = None

    def aged(self, time):
        if not math.isfinite(time) or time < 0 or (self.stamp is not None and time < self.stamp):
            raise ValueError('INVALID_EVALUATION_TIME')
        prev = time if self.stamp is None else self.stamp
        dt = (time - prev) / self.ts
        unprotected = np.maximum(0., time - np.maximum(prev, self.last_hit + .5*self.ts))
        return (self.s * np.exp(-unprotected / (60*self.ts)), self.f * math.exp(-(time-prev)/self.observation_lifetime),
                self.o * math.exp(-(time-prev)/self.observation_lifetime), self.c * math.exp(-dt/10))

    def update(self, time, evidence, sensor_xy):
        if self.stamp is not None and time <= self.stamp:
            raise ValueError('DUPLICATE_OBSERVATION' if time == self.stamp else 'LATE_OBSERVATION')
        xy = np.asarray(sensor_xy, dtype=float)
        hit, free = evidence.hit, evidence.free
        if (xy.shape != (2,) or not np.isfinite(xy).all() or
                any(a.shape != self.s.shape or a.dtype != bool for a in (hit, free))
                or np.any(hit & free)):
            raise ValueError('INVALID_CELL_EVIDENCE')
        continuous = evidence.continuous_hit
        if continuous is not None and (continuous.shape != hit.shape or continuous.dtype != bool
                                       or np.any(continuous & ~hit)):
            raise ValueError('INVALID_CONTINUOUS_HIT')
        s, f, o, c = self.aged(time)
        exposure = 1. if self.stamp is None else min(1., (time - self.stamp) / self.ts)
        observed = free | hit
        o[observed] += (1-o[observed]) * -math.expm1(-2*exposure)
        # Keep a recent hit through isolated missing returns. Count independent
        # free observations, but delay their effect on S, F and C together.
        counter = free & ((s >= .4) | (self.p >= .7))
        self.counter[hit | (time - self.last_counter > 2*self.ts)] = 0
        self.counter[counter] = np.minimum(3, self.counter[counter]+1)
        self.last_counter[counter] = time
        if self.clear_after > 1:
            free = free & ~(counter & (self.counter < self.clear_after))
        f[hit] *= math.exp(-3*exposure)
        f[free] += (1-f[free]) * -math.expm1(-exposure)
        counter &= free
        c[hit] = 0.
        c[counter] += (1-c[counter]) * -math.expm1(-exposure)
        clear = free & (time >= self.last_hit + .5*self.ts)
        s[clear] *= np.exp(-2*c[clear]*exposure)
        s[hit] += (1-s[hit]) * -math.expm1(-2*exposure)
        self.last_hit[hit] = time
        if continuous is not None:
            self.last_continuous_hit[continuous] = time
        self.history = [item for item in self.history if time-item[0] <= 20*self.ts]
        if hit.any():
            self.history.append((time, xy.copy(), hit.copy()))
        counts = np.zeros_like(self.counter)
        for _, _, mask in self.history:
            counts += mask
        candidate = hit & (counts >= 3) & (o >= .8) & (c <= .2)
        rows, cols = np.nonzero(candidate)
        confirmed = np.zeros_like(hit)
        if rows.size:
            cx = self.grid.x + (cols+.5)*self.grid.step
            cy = self.grid.y + (rows+.5)*self.grid.step
            pairs = []
            supported = np.zeros(rows.size, dtype=bool)
            for _, view, mask in self.history:
                dx, dy = cx-view[0], cy-view[1]
                angle = np.arctan2(dy, dx)
                angle[(dx == 0) & (dy == 0)] = np.nan
                current = mask[rows, cols]
                for other, old_angle, old in pairs:
                    baseline = math.hypot(*(view-other))
                    delta = abs((angle-old_angle+np.pi) % (2*np.pi)-np.pi)
                    supported |= current & old & ((baseline >= self.radius/2) | (delta >= .18))
                pairs.append((view, angle, current))
                if supported.all():
                    break
            confirmed[rows, cols] = supported
        self.p[confirmed] = np.maximum(.75, self.p[confirmed] +
                                          (1-self.p[confirmed]) * -math.expm1(-.5*exposure))
        release = counter & (f >= .7) & (c >= .7) & (self.counter >= 3)
        self.p[release] *= math.exp(-.5*exposure)
        self.s, self.f, self.o, self.c = s, f, o, c
        self.stamp = time

    def evaluate(self, time, robot_xy=None):
        s, f, o, c = self.aged(time)
        ef = f*c
        q = np.maximum(self.p, s*(1-ef))
        result = dict(S=s, P=self.p.copy(), F=f, O=o, C=c, E_f=ef, Q=q, U=1-o,
                      source_time=self.stamp, last_hit=self.last_hit.copy(), eta=None, R=None)
        if robot_xy is not None:
            px, py = robot_xy
            if not all(map(math.isfinite, (px, py))):
                raise ValueError('INVALID_ROBOT_POSITION')
            x = self.grid.x + (np.arange(self.grid.width)+.5)*self.grid.step - px
            y = self.grid.y + (np.arange(self.grid.height)[:, None]+.5)*self.grid.step - py
            d = np.maximum(0., np.hypot(x, y)-self.radius)
            eta = .25*np.exp(-d/(2*self.radius))
            result.update(eta=eta, R=q+(1-q)*q*eta)
        return result
