"""Construct observable center-space channels from current phase 3 candidates."""
import math
from dataclasses import asdict

import numpy as np

from .identity import stable_hash
from .shared_safety import immediate_hazard


def _nearest(grid, xy, cells):
    """Distance to closed cell area, retaining the nearest row and column."""
    rows, cols = cells
    if not rows.size:
        return None, None
    x0 = grid.x + cols*grid.step
    y0 = grid.y + rows*grid.step
    dx = np.maximum(0., np.maximum(x0-xy[0], xy[0]-x0-grid.step))
    dy = np.maximum(0., np.maximum(y0-xy[1], xy[1]-y0-grid.step))
    squared = dx*dx + dy*dy
    idx = squared.argmin()
    return math.sqrt(squared[idx]), [int(rows[idx]), int(cols[idx])]


def _channel(mapping, branch, obstacles, length_limit):
    path = np.asarray(branch['path'], dtype=float)
    ds = np.hypot(*np.diff(path, axis=0).T)
    arc = np.r_[0., np.cumsum(ds)]
    length = min(arc[-1], length_limit)
    grid = mapping.grid
    min_radius = grid.step/4
    count = math.ceil(length/min(grid.step/2, min_radius))
    offsets = np.linspace(0., length, count+1)
    centers = np.column_stack([np.interp(offsets, arc, coords) for coords in path.T])
    disks = []
    cut = None
    for offset, center in zip(offsets, centers):
        x, y = center.tolist()
        boundary = min(x-grid.x, y-grid.y, grid.x+grid.width*grid.step-x,
                       grid.y+grid.height*grid.step-y)
        margins = dict(MAP_BOUNDARY=boundary-mapping.radius)
        sources = {}
        for key, cells in obstacles.items():
            distance, sources[key] = _nearest(grid, center, cells)
            margins[key] = distance-mapping.radius if distance is not None else None
        limiting = min((k for k in margins if margins[k] is not None), key=margins.get)
        radius = .95*min(mapping.radius, margins[limiting])
        item = dict(s=float(offset), xy=[x,y], radius=radius, margins=margins,
                    limiting=limiting, cells=sources)
        if radius < min_radius:
            cut = dict(reason='INSUFFICIENT_RADIUS', **item)
            break
        if disks and math.dist(disks[-1]['xy'], center) >= disks[-1]['radius']+radius:
            cut = dict(reason='DISCONNECTED_DISKS', **item)
            break
        disks.append(item)
    return dict(branch_id=branch['id'], disks=disks, truncation=cut,
                length=disks[-1]['s'] if disks else 0., requested_length=float(length),
                connected_prefix=len(disks)>1)


def build_channels(mapping, now, xy, guidance, length_limit):
    if not math.isfinite(length_limit) or length_limit <= 0:
        raise ValueError('INVALID_CHANNEL_LENGTH')
    report = dict(schema='uoa.phase4.channels.v1', time=now, source_time=mapping.stamp,
                  context_id=guidance.get('context_id'), channels=[], reasons=[], start=xy, motion_allowed=False)
    if not guidance.get('branches'):
        report['reasons'] = guidance.get('reasons') or ['NO_GUIDANCE_BRANCH']
        return report
    if (not math.isfinite(now) or mapping.stamp is None or not 0 <= now-mapping.stamp <= .3
            or now != guidance['time'] or mapping.stamp != guidance['source_time']
            or list(xy) != list(guidance['start']) or guidance['grid'] != asdict(mapping.grid)
            or guidance['radius'] != mapping.radius):
        report['reasons'].append('GUIDANCE_INPUT_MISMATCH')
        return report
    state = mapping.evaluate(now, xy)
    occupied = state['P'] >= .7
    digest = stable_hash([occupied.tolist(), state['U'].tolist()])
    if digest != guidance['map_digest']:
        report['reasons'].append('GUIDANCE_MAP_CHANGED')
        return report
    obstacles = dict(PERSISTENT_OBSTACLE=np.nonzero(occupied),
                     OBSERVATION=np.nonzero((state['F'] < .5) | (state['O'] <= .25)),
                     IMMEDIATE_RISK=np.nonzero(immediate_hazard(mapping, now, state)))
    report['channels'] = [_channel(mapping, b, obstacles, length_limit) for b in guidance['branches']]
    return report
