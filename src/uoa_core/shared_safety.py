"""Offline safety assessment for constant-speed straight motion and braking."""
import math
from dataclasses import dataclass

import numpy as np

from .swept_grid import disk_contacts


@dataclass(frozen=True)
class StopModel:
    first_segment: float
    latency: float
    deceleration: float
    brake_margin: float = 0.
    position_error: float = 0.

    def __post_init__(self):
        values = vars(self).values()
        if (not all(math.isfinite(v) and v >= 0 for v in values)
                or self.deceleration == 0 or self.latency == 0):
            raise ValueError('INVALID_STOP_MODEL')


def immediate_hazard(mapping, now, layers):
    recent = now-mapping.last_continuous_hit <= min(.3, 2*mapping.ts)
    return recent & (layers['S'] >= .4) & (layers['R'] >= .75)


def assess_straight(mapping, now, pose_stamp, xy, heading, speed, model):
    """Speed is the longitudinal speed for the declared straight-motion model."""
    fallback = 'HOLD' if speed == 0 else 'BRAKE'
    report = dict(action=fallback, reasons=[], limits=[], required_distance=None,
                  stopping_time=None, margin=None)
    if pose_stamp is None or xy is None:
        report['reasons'].append('POSE_MISSING')
        return report
    if (len(xy) != 2 or not all(math.isfinite(v) for v in (*xy, now, pose_stamp, heading, speed))
            or speed < 0 or min(now, pose_stamp) < 0):
        report['reasons'].append('INVALID_PREDICTION')
        return report
    stamp = mapping.stamp
    if not 0 <= now-pose_stamp <= .2:
        report['reasons'].append('POSE_TIME_INVALID')
    if stamp is None or not 0 <= now-stamp <= .3:
        report['reasons'].append('SONAR_TIME_INVALID')
    if stamp is not None and abs(stamp-pose_stamp) > .2:
        report['reasons'].append('CROSS_SOURCE_SKEW')
    if report['reasons']:
        return report

    g = mapping.grid
    layers = mapping.evaluate(now, xy)
    coast = model.first_segment + model.latency
    stop = coast + speed/model.deceleration
    travel = speed*coast + speed**2/(2*model.deceleration)
    required = travel + (model.brake_margin if speed else 0.)
    report.update(required_distance=required, stopping_time=stop)
    radius = mapping.radius + model.position_error
    dx, dy = math.cos(heading), math.sin(heading)
    xs = g.x + np.arange(g.width)*g.step
    ys = g.y + np.arange(g.height)[:, None]*g.step
    enter, leave = disk_contacts(xy, (dx, dy), radius, xs, ys, g.step)
    along = np.isfinite(enter) & (enter <= leave)

    # Invert the straight coast/brake displacement at the last contact.
    # Cells beyond the stop are evaluated at stop time for the margin report.
    distance = np.clip(leave, 0., travel)
    remaining = np.maximum(0., speed**2 - 2*model.deceleration*(distance-speed*coast))
    if speed:
        latest = np.where(distance <= speed*coast, distance/speed,
                          coast + (speed-np.sqrt(remaining))/model.deceleration)
        latest = np.where(leave >= travel, stop, latest)
    else:
        latest = np.full(enter.shape, stop)
    decay = np.exp(-latest/(mapping.observation_lifetime))
    free = layers['F']*decay
    observed = layers['O']*decay
    hazardous = immediate_hazard(mapping, now, layers)
    limits = []
    for code, mask in [('PERSISTENT_OBSTACLE', layers['P'] >= .7),
                       ('IMMEDIATE_RISK', hazardous),
                       ('FREE_INSUFFICIENT', free < .5),
                       ('OBSERVATION_INSUFFICIENT', observed <= .25)]:
        candidates = along & mask
        if candidates.any():
            row, col = np.unravel_index(np.argmin(np.where(candidates, enter, np.inf)), enter.shape)
            limits.append(dict(reason=code, distance=float(enter[row,col]), cell=(int(row),int(col)),
                               checked_at=float(latest[row,col])))
    # The footprint must stay strictly inside the finite map at all times.
    boundary = math.inf
    for origin, direction, low, high in ((xy[0],dx,g.x,g.x+g.width*g.step),
                                         (xy[1],dy,g.y,g.y+g.height*g.step)):
        if not low+radius < origin < high-radius:
            boundary = 0.
        elif direction > 0:
            boundary = min(boundary, (high-radius-origin)/direction)
        elif direction < 0:
            boundary = min(boundary, (low+radius-origin)/direction)
    limits.append(dict(reason='MAP_BOUNDARY', distance=boundary, cell=None))
    limits.sort(key=lambda item: item['distance'])
    report.update(limits=limits, margin=limits[0]['distance']-required)
    report['reasons'] = [item['reason'] for item in limits if item['distance'] <= required]
    if not report['reasons']:
        report['action'] = 'PASS' if speed else 'HOLD'
    return report
