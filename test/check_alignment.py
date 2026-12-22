"""Offline diagnostic for pose association. Never change the online TF by a fixed lag."""

import argparse
from pathlib import Path

import numpy as np

from layouts import walls
from uoa_core.navigation import sonar_hits


def alignment(path):
    with np.load(path) as data:
        poses = data["origin"]
        rotations = data["rot"]
        pings = zip(data["image"], data["ranges"], data["angles"])
        stamp = data["time"]
    boxes = list(walls(path.stem))
    if not boxes:
        raise ValueError("Need at least one wall")
    errors = []
    for k, (image, ranges, angles) in enumerate(pings):
        if k < 2 or k + 2 >= len(stamp) or stamp[k + 2] - stamp[k - 2] > 1.2:
            continue
        rays = sonar_hits(image, ranges, angles, np.zeros(3), np.eye(3))
        if not len(rays):
            continue
        world = (
            rays @ rotations[k - 2 : k + 3, :2, :2].transpose(0, 2, 1)
            + poses[k - 2 : k + 3, None, :2]
        )
        gap = np.full(world.shape[:2], np.inf)
        for box in boxes:
            # Absolute signed distance to the boundary, including interior returns.
            q = abs(world - box.mean(axis=0)) - np.ptp(box, axis=0) / 2
            d = np.linalg.norm(q.clip(min=0), axis=2) + q.max(axis=2).clip(max=0)
            gap = np.minimum(gap, abs(d))
        errors.append(gap.mean(axis=1))
    if not errors:
        raise ValueError("No comparable frames")
    return len(errors), np.mean(errors, axis=0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inputs", type=Path, nargs="+")
    print("Frames, mean surface error (m) at offsets -2 -1 0 +1 +2")
    for path in parser.parse_args().inputs:
        count, errors = alignment(path)
        print(path, count, errors.round(4))
