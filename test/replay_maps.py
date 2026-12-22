"""Paired map diagnostics for short, depth-spanning box scenes."""

import argparse
import json
import time
from pathlib import Path

import numpy as np

from layouts import walls
from sonar_truth import visible
from uoa_core.research_map import Survey


class Odds:
    def __init__(self, lifetime=np.inf):
        self.lifetime = lifetime
        self.last = None

    def update(self, t, grid, obs):
        # Track the same moving lattice as Survey.
        if self.last is not None:
            elapsed = t - self.last
            self.logit *= np.exp(-elapsed / self.lifetime)
            dx, dy = np.rint((grid.center - self.center) / grid.step).astype(int)
            if dx or dy:
                self.logit = np.roll(self.logit, (-dy, -dx), axis=(0, 1))
                if dy:
                    self.logit[slice(-dy, None) if dy > 0 else slice(None, -dy), :] = 0
                if dx:
                    self.logit[:, slice(-dx, None) if dx > 0 else slice(None, -dx)] = 0
        else:
            self.logit = np.zeros_like(obs.hit, dtype=float)
        self.last, self.center = t, grid.center.copy()
        self.logit[obs.hit] += np.log(0.7 / 0.3)
        self.logit[obs.free] += np.log(0.4 / 0.6)
        self.logit.clip(-4, 4, out=self.logit)
        return self.logit >= 0.8, self.logit <= -0.4


class Counts:
    def __init__(self):
        self.total = np.zeros(6, dtype=int)
        self.ms = []

    def add(self, truth, clear, hit, free, duration):
        self.total += [
            truth.sum(),
            clear.sum(),
            (truth & hit).sum(),
            (clear & hit).sum(),
            (truth & free).sum(),
            (clear & free).sum(),
        ]
        self.ms.append(1000 * duration)

    def summary(self):
        n, m, tp, fp, unsafe, coverage = map(int, self.total)

        def ratio(a, b):
            return round(a / b, 5) if b else None

        return dict(
            surface=n,
            clear=m,
            tp=tp,
            fp=fp,
            unsafe=unsafe,
            precision=ratio(tp, tp + fp),
            recall=ratio(tp, n),
            f1=ratio(2 * tp, n + tp + fp),
            false_free=ratio(unsafe, n),
            coverage=ratio(coverage, m),
            p95_ms=round(np.percentile(self.ms, 95), 3),
        )


def replay(path, dropout=0):
    with np.load(path) as data:
        frames = list(
            zip(*(data[k] for k in ("time", "xyz", "image", "ranges", "angles", "origin", "rot")))
        )
    boxes = list(walls(path.stem))
    survey = Survey(-76)
    odds = {"odds": Odds(), "decay": Odds(11.4)}
    variants = {
        "v1": survey,
        "confirm2": Survey(-76, clear_after=2),
        "confirm3": Survey(-76, clear_after=3),
    }
    counters = {k: Counts() for k in ["frame", *odds, *variants]}
    rng = np.random.RandomState(261222)
    for t, xyz, image, ranges, angles, origin, rot in frames:
        if dropout and rng.uniform() < dropout:
            image = np.zeros_like(image)
        xy = xyz[:2]
        start = time.perf_counter()
        obs = survey.project(xy, image, ranges, angles, origin, rot)
        cost = time.perf_counter() - start
        truth, clear = visible(survey, boxes, origin, rot, angles)
        counters["frame"].add(truth, clear, obs.hit, obs.free, cost)
        for name, method in odds.items():
            start = time.perf_counter()
            hit, free = method.update(t, survey, obs)
            counters[name].add(truth, clear, hit, free, cost + time.perf_counter() - start)
        for name, variant in variants.items():
            if variant is not survey:
                variant.move(xy)
            start = time.perf_counter()
            variant.core.update(t, obs, origin[:2])
            state = variant.core.evaluate(t, xy)
            hit = (state["P"] >= 0.7) | (state["R"] >= 0.55)
            free = ~hit & (state["F"] >= 0.5) & (state["O"] > 0.25)
            counters[name].add(truth, clear, hit, free, cost + time.perf_counter() - start)
    return {k: v.summary() for k, v in counters.items()}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inputs", type=Path, nargs="+")
    parser.add_argument("--dropout", type=float, default=0.0)
    args = parser.parse_args()
    if not 0 <= args.dropout <= 1:
        parser.error("dropout must be a probability")
    for path in args.inputs:
        print(json.dumps({str(path): replay(path, args.dropout)}), flush=True)
