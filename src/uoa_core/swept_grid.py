"""Ray contact intervals for a disk swept across closed axis-aligned cells."""
import math

import numpy as np


def axis_interval(origin, direction, low, high):
    if direction == 0:
        valid = (low <= origin) & (origin <= high)
        return np.where(valid, -np.inf, np.inf), np.where(valid, np.inf, -np.inf)
    a, b = (low-origin)/direction, (high-origin)/direction
    return np.minimum(a, b), np.maximum(a, b)


def disk_contacts(xy, direction, radius, xs, ys, step):
    """Intersect the center ray with each cell dilated by the actual disk."""
    x, y = xy
    dx, dy = direction
    entry = np.full(np.broadcast(xs, ys).shape, np.inf)
    exit_at = np.full_like(entry, -np.inf)

    def include(lo, hi):
        valid = lo <= hi
        np.minimum(entry, np.where(valid, lo, np.inf), out=entry)
        np.maximum(exit_at, np.where(valid, hi, -np.inf), out=exit_at)

    for rx, ry in ((radius, 0.), (0., radius)):
        a, b = axis_interval(x, dx, xs-rx, xs+step+rx)
        c, d = axis_interval(y, dy, ys-ry, ys+step+ry)
        include(np.maximum(a, c), np.minimum(b, d))
    for cx, cy in ((xs,ys), (xs+step,ys), (xs,ys+step), (xs+step,ys+step)):
        vx, vy = cx-x, cy-y
        along = vx*dx + vy*dy
        across = abs(vx*dy - vy*dx)
        half = np.sqrt(np.maximum(0., (radius-across)*(radius+across)))
        include(np.where(across <= radius, along-half, math.inf), along+half)
    return np.maximum(entry, 0.), exit_at
