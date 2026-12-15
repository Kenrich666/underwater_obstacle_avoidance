"""Single-ping evidence on a fixed ENU grid. Angles are in radians."""
import base64
import math
from dataclasses import dataclass
from time import perf_counter

import numpy as np

from .runtime import PROFILE


@dataclass(frozen=True)
class Grid:
    x: float
    y: float
    step: float
    width: int
    height: int
    z_min: float
    z_max: float

    def __post_init__(self):
        if not all(map(math.isfinite, (self.x, self.y, self.step, self.z_min, self.z_max))):
            raise ValueError('GRID_NONFINITE')
        if (self.step <= 0 or self.z_max < self.z_min or
                any(type(n) is not int or n <= 0 for n in (self.width, self.height))):
            raise ValueError('GRID_INVALID')


@dataclass(frozen=True)
class Calibration:
    """One uniformly calibrated forward sector, with conservative angular widths."""
    min_range: float
    max_range: float
    threshold: int
    cluster_width: float
    range_error: float
    az_half_width: float
    el_half_width: float
    allow_free: bool = False

    def __post_init__(self):
        if not all(map(math.isfinite, (self.min_range, self.max_range, self.cluster_width,
                                       self.range_error, self.az_half_width, self.el_half_width))):
            raise ValueError('CALIBRATION_NONFINITE')
        if (not 0 <= self.min_range < self.max_range or self.range_error < 0
                or self.cluster_width <= 0 or type(self.threshold) is not int
                or not 1 <= self.threshold <= 255 or type(self.allow_free) is not bool
                or not all(0 < a < math.pi / 2 for a in (self.az_half_width, self.el_half_width))):
            raise ValueError('CALIBRATION_INVALID')


def decode(arrival):
    if arrival.get('errors') or 'sensor_pose' not in arrival or 'sonar' not in arrival:
        raise ValueError('INPUT_INCONSISTENT')
    sonar = arrival['sonar']
    pose = arrival['sensor_pose']
    if (arrival['source'] != 'sonar' or arrival['errors'] or sonar['profile'] != PROFILE
            or arrival['frame'] != 'blueview_p900_forward_sonar_optical_link'
            or pose['frame'] != 'blueview_p900_link' or not math.isfinite(arrival['stamp'])
            or arrival['stamp'] < 0 or pose['stamp'] != arrival['stamp']):
        raise ValueError('INPUT_INCONSISTENT')
    beams = sonar['beams']
    ranges = np.asarray(sonar['ranges'], dtype=float)
    directions = np.asarray(sonar['directions'], dtype=float)
    position = np.asarray(pose['position'], dtype=float)
    quat = np.asarray(pose['quaternion'], dtype=float)
    if (type(beams) is not int or not 1 <= beams <= 512 or ranges.ndim != 1
            or not 2 <= ranges.size <= 4096 or not np.isfinite(ranges).all()
            or ranges[0] < 0 or not (np.diff(ranges) > 0).all()
            or directions.shape != (beams, 3) or not np.isfinite(directions).all()
            or np.any(abs((directions**2).sum(axis=1) - 1) > 1e-4)
            or np.any(abs(directions[:, 2]) > 1e-8) or np.any(directions[:, 0] <= 0)):
        raise ValueError('SONAR_GEOMETRY_INVALID')
    if (position.shape != (3,) or quat.shape != (4,) or not np.isfinite(position).all()
            or not np.isfinite(quat).all() or abs(quat @ quat - 1) > 1e-4):
        raise ValueError('TF_INVALID')
    encoded = sonar['intensity_u8_base64']
    size = ranges.size * beams
    if len(encoded) != 4 * ((size + 2) // 3):
        raise ValueError('SONAR_DATA_SIZE')
    data = np.frombuffer(base64.b64decode(encoded, validate=True), dtype=np.uint8)
    if data.size != size:
        raise ValueError('SONAR_DATA_SIZE')
    azimuth = np.arctan2(directions[:, 1], directions[:, 0])
    return ranges, data.reshape(-1, beams), azimuth, position, quat / np.linalg.norm(quat)


def first_returns(ranges, image, calibration):
    """Return original inclusive bin bounds (-1 for miss) and first suspect range."""
    edges = np.empty(len(ranges) + 1)
    edges[1:-1] = (ranges[1:] + ranges[:-1]) / 2
    edges[0] = max(0., 2 * ranges[0] - edges[1])
    edges[-1] = 2 * ranges[-1] - edges[-2]
    active = image >= calibration.threshold
    # A candidate straddling the near boundary can still occlude the usable sector.
    active &= ((edges[1:] >= calibration.min_range) &
               (edges[:-1] <= calibration.max_range))[:, None]
    padded = np.pad(active, ((1, 1), (0, 0)))
    transitions = np.diff(padded.view(np.int8), axis=0).T
    beams, starts = np.nonzero(transitions == 1)
    _, ends = np.nonzero(transitions == -1)
    bins = np.full((image.shape[1], 2), -1, dtype=int)
    suspect = np.full(image.shape[1], np.inf)
    np.minimum.at(suspect, beams, edges[starts])
    widths = (np.minimum(edges[ends], calibration.max_range) -
              np.maximum(edges[starts], calibration.min_range))
    valid = widths >= calibration.cluster_width
    first_beams, first = np.unique(beams[valid], return_index=True)
    bins[first_beams, 0] = starts[valid][first]
    bins[first_beams, 1] = ends[valid][first] - 1
    return edges, bins, suspect


@dataclass
class FrameEvidence:
    # Arrays use [row=y, column=x]. Binary supports for the uniform calibration.
    hit: np.ndarray
    free: np.ndarray
    bins: np.ndarray
    timings_ms: dict
    continuous_hit: np.ndarray = None

    @property
    def observed(self):
        return self.hit | self.free


def convert_frame(arrival, grid, calibration, *, motion_verified):
    """Convert one accepted v3 sonar arrival. Caller verifies ping motion and age."""
    if motion_verified is not True:
        raise ValueError('MOTION_UNVERIFIED')
    start = perf_counter()
    ranges, image, azimuth, position, quat = decode(arrival)
    decoded = perf_counter()
    edges, bins, suspect = first_returns(ranges, image, calibration)
    extracted = perf_counter()

    # Enclose each entire world cell prism in a sphere. In sensor coordinates
    # this gives an outer hit envelope and an inner test for full free coverage.
    x = grid.x + (np.arange(grid.width) + .5) * grid.step - position[0]
    y = grid.y + (np.arange(grid.height)[:, None] + .5) * grid.step - position[1]
    z = (grid.z_min + grid.z_max) / 2 - position[2]
    radius = math.hypot(grid.step / math.sqrt(2), (grid.z_max - grid.z_min) / 2)
    qx, qy, qz, w = quat
    sx = (1-2*(qy*qy+qz*qz))*x + 2*(qx*qy+w*qz)*y + 2*(qx*qz-w*qy)*z
    sy = 2*(qx*qy-w*qz)*x + (1-2*(qx*qx+qz*qz))*y + 2*(qy*qz+w*qx)*z
    sz = 2*(qx*qz+w*qy)*x + 2*(qy*qz-w*qx)*y + (1-2*(qx*qx+qy*qy))*z
    horizontal = np.hypot(sx, sy)
    distance = np.hypot(horizontal, sz)
    bearing = np.arctan2(sy, sx)
    elevation = abs(np.arctan2(sz, horizontal))
    az_margin = np.arcsin(radius / np.maximum(radius, horizontal))
    az_margin[horizontal <= radius] = np.pi
    el_margin = np.arcsin(radius / np.maximum(radius, distance))
    lo, hi = bearing - az_margin, bearing + az_margin
    min_d, max_d = distance - radius, distance + radius
    hits = np.zeros(distance.shape, dtype=bool)
    continuous_hit = np.zeros_like(hits)
    possible = ((elevation - el_margin <= calibration.el_half_width) &
                (min_d <= calibration.max_range + calibration.range_error) &
                (max_d >= calibration.min_range - calibration.range_error))
    inside = ((elevation + el_margin <= calibration.el_half_width) &
              (min_d >= max(edges[0], calibration.min_range) + calibration.range_error))
    # Merge adjacent reliable angular intervals for each cell. A beam may
    # extend a covered prefix only if it reaches the prefix with no gap.
    covered = lo.copy()
    for b in np.argsort(azimuth, kind='stable'):
        first, last = bins[b]
        if first < 0:
            continue
        left = azimuth[b] - calibration.az_half_width
        right = azimuth[b] + calibration.az_half_width
        near = max(calibration.min_range, edges[first]) - calibration.range_error
        far = min(calibration.max_range, edges[last+1]) + calibration.range_error
        difference = abs(bearing - azimuth[b])
        separation = np.minimum(difference, 2*np.pi - difference)
        beam_hit = possible & (separation <= calibration.az_half_width + az_margin) & (min_d <= far) & (max_d >= near)
        hits |= beam_hit
        if last > first:
            continuous_hit |= beam_hit
        if calibration.allow_free:
            extend = inside & (max_d < suspect[b] - calibration.range_error)
            extend &= (left <= covered) & (right > covered)
            covered[extend] = right
    through = inside & (covered >= hi) & ~hits if calibration.allow_free else np.zeros_like(hits)
    end = perf_counter()
    return FrameEvidence(hits, through, bins, dict(decode=(decoded-start)*1000,
                         first_return=(extracted-decoded)*1000, grid=(end-extracted)*1000), continuous_hit)
