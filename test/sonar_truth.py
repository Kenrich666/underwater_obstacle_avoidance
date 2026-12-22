"""Independent slab intersections with static axis-aligned vertical walls."""

import numpy as np


def ray_ranges(boxes, xy, rays):
    """Return first surface range for each 2D direction, retaining occlusion."""
    nearest = np.full(len(rays), np.inf)
    for box in boxes:
        lo = box.min(axis=0) - xy
        hi = box.max(axis=0) - xy
        parallel = abs(rays) < 1e-12
        scale = np.where(parallel, 1.0, rays)
        a, b = lo / scale, hi / scale
        near = np.where(parallel, -np.inf, np.minimum(a, b)).max(axis=1)
        far = np.where(parallel, np.inf, np.maximum(a, b)).min(axis=1)
        valid = ~np.any(parallel & ((lo > 0) | (hi < 0)), axis=1)
        valid &= far >= np.maximum(near, 0)
        nearest = np.minimum(nearest, np.where(valid, np.maximum(near, 0), np.inf))
    return nearest


def visible(grid, boxes, origin, rot, angles):
    """Score only the front surface and cells in front of it in the common fan."""
    direction = np.column_stack((np.cos(angles), -np.sin(angles))) @ rot[:2, :2].T
    direction /= np.linalg.norm(direction, axis=1, keepdims=True)
    distance = ray_ranges(boxes, origin[:2], direction)
    ok = (abs(angles) < 0.76) & (distance > 0.4) & (distance < 8.5)
    i, j = grid.cells(origin[:2] + direction[ok] * distance[ok, None]).T
    surface = np.zeros_like(grid.hits)
    surface[j, i] = True
    x = grid.axis[None, :] + grid.center[0] - origin[0]
    y = grid.axis[:, None] + grid.center[1] - origin[1]
    r = np.hypot(x, y)
    az = np.arctan2(-rot[0, 1] * x - rot[1, 1] * y, rot[0, 0] * x + rot[1, 0] * y)
    free = (abs(az) < 0.76) & (r > 0.4) & (r < 8.5) & ~surface
    unit = np.stack(np.broadcast_arrays(x, y), axis=-1)[free] / r[free, None]
    free[free] = r[free] + grid.step / np.sqrt(2) < ray_ranges(boxes, origin[:2], unit)
    return surface, free
