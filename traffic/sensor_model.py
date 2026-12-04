"""A cheap sensor for every car: what a roof lidar would see of the cars around it, without tracing a lidar.

The user, December 3, 2026: "i like the ideas from 3 both the calibration to fit into simulate lidar and the cheap
model and the performance savings. start working on that." (documentation/policy-everywhere-and-gains-v01.md,
section 7: an RTX lidar on every car is not feasible live, so every car gets this model and a few hero cars get the
RTX lidar the model is fitted to.)

What it models, for each sensing car, from the cars' true poses and sizes only:

- **A ring of azimuth bins** (`bin_deg`, 0.5 degrees: the light lidar profile's horizontal step). Each bin is one
  vertical fan of elevation beams from the sensor (`beams`, 32 from -15 to +10 degrees).
- **Cars are boxes**: length by width by height. In a bin the cars are taken nearest first.
- **A nearer car hides what is below the sight line over its top.** The sensor is on the roof (`sensor_height_m`),
  so it looks over a car of its own height and still sees the upper part of the car behind; a taller vehicle hides
  more. The first calibration (December 3, 2026) showed why this is needed: with cars as walls of unlimited height
  the RTX lidar detected 37% of the cars the model called fully hidden.
- **Range.** A ray ends at `range_m`.
- **Decks.** Cars more than `deck_dz_m` above or below the sensing car are on another deck of the interchange and are
  neither seen nor in the way.

For each (sensing car, seen car) pair it returns the bins in which at least one beam lands on the seen car (`hits`),
the bins it would fill with no other car there (`span`), the number of beams that land on it summed over its bins
(`expected`: the lidar returns to expect), and the nearest hit's range and bearing. `Detection` turns `expected`
into a probability of being detected and a range error. Its numbers are what the RTX lidar calibration fits
(experiments/sensor_calibration.py); the defaults here are placeholders until a fit is loaded.

What it does not model: the road itself (barriers, deck edges, crests and curves hiding a car), rain or dust,
reflectivity, the car's own body in the way of its lidar, and anything that is not a car. Those are reasons the
calibration is done against the RTX lidar on the real model rather than assumed.

Coordinates are the LA model's (ENU metres, as SUMO's network built by traffic/la_loop_network.py). `from_sumo`
converts SUMO's front-bumper position and compass angle to the box centre and a mathematical yaw.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, asdict
from pathlib import Path

import numpy as np

SETTINGS = dict(
    range_m=120.,          # a ray's reach (the earlier actor's neighbour range, documentation/sensor-input-audit.md)
    bin_deg=.5,            # azimuth step of the light lidar profile (documentation/realtime-lidar.md)
    deck_dz_m=2.5,         # cars further apart in height are on another deck
    sensor_height_m=1.8,   # roof lidar origin above the road (documentation/cooperative-lidar-summary.md, item 3)
    car_height_m=1.5,      # a car's height when none is given (SUMO's default, and the viewer's block car)
    body_bottom_m=.2,      # below this a beam passes under the body
    beams_deg=(-15., 10.), # the light lidar profile's elevation beams, evenly spaced (read back from the RTX lidar
    beams=32,              #   on December 3, 2026: -15.0, -14.19, ... 10.0)
)
GROUP = 128                # sensing cars swept together: small groups keep the ray arrays in the processor's cache
def from_sumo(x, y, angle_deg, length):
    """SUMO gives the front bumper's centre and a compass angle (degrees clockwise from north). Returns the box
    centre and the yaw in radians, counter-clockwise from +x (east)."""
    yaw = np.deg2rad(90. - np.asarray(angle_deg, float))
    half = np.asarray(length, float) / 2.
    return np.asarray(x, float) - half * np.cos(yaw), np.asarray(y, float) - half * np.sin(yaw), yaw


def _grid(x, y, reach):
    """The cars in a grid of `reach`-sized cells, sorted by cell, for `_pairs`."""
    cx, cy = np.floor(x / reach).astype(np.int64), np.floor(y / reach).astype(np.int64)
    cx -= cx.min()
    cy -= cy.min()
    width = int(cy.max()) + 3
    key = (cx + 1) * width + (cy + 1)
    order = np.argsort(key, kind='stable')
    return cx, cy, width, order, key[order]


def _pairs(x, y, z, egos, reach, deck_dz, grid=None):
    """Directed (ego, target) pairs within `reach` in the plane and on the same deck. A grid of `reach`-sized cells:
    each sensing car looks in its own cell and the eight around it. `grid`: `_grid(x, y, reach)`, if already made."""
    cx, cy, width, order, sorted_key = _grid(x, y, reach) if grid is None else grid
    ego_parts, target_parts = [], []
    for ox in (-1, 0, 1):
        for oy in (-1, 0, 1):
            wanted = (cx[egos] + 1 + ox) * width + (cy[egos] + 1 + oy)
            start = np.searchsorted(sorted_key, wanted, 'left')
            count = np.searchsorted(sorted_key, wanted, 'right') - start
            total = int(count.sum())
            if not total:
                continue
            ego_parts.append(np.repeat(egos, count))
            target_parts.append(order[np.repeat(start, count) + np.arange(total)
                                      - np.repeat(np.cumsum(count) - count, count)])
    if not ego_parts:
        return np.zeros(0, int), np.zeros(0, int)
    ego, target = np.concatenate(ego_parts), np.concatenate(target_parts)
    keep = ((ego != target) & (np.abs(z[ego] - z[target]) <= deck_dz)
            & ((x[ego] - x[target]) ** 2 + (y[ego] - y[target]) ** 2 <= reach * reach))
    return ego[keep], target[keep]


def scan(x, y, z, yaw, length, width, egos=None, settings=None, height=None, sectors=None):
    """One sweep for each sensing car.

    x, y, z, yaw, length, width: arrays over all cars (box centres, metres and radians).
    egos: indices of the sensing cars (default: every car).
    sectors: if given (it must divide the 720 bins), also return `free_range_m`, an array (sensing cars in sorted
        order, `sector_egos`; sectors) giving, for each sector of 360/sectors degrees counter-clockwise from +x (the
        world frame, starting at bearing 0), the smallest over its bins of the range to the first car surface in
        that bin, or range_m if a bin holds no car. Up to that range the whole sector is seen; beyond it some bin's
        view is blocked below the sight line over the nearer car's roof.
    Returns a dict of arrays over the seen pairs, sorted by sensing car and then seen car: ego, target, hits, span,
    range_m (nearest hit), bearing (radians, world frame, of the seen car's middle), expected (beams landing on the
    car, summed over its bins), and `rays` (how many (pair, bin) rays were evaluated: the cost).

    v02 (December 4, 2026) gives the same answer as v01 on the bench's 300 steps of the whole LA model
    (documentation/sensor-model-v02.md) in about half the time: the sensing cars are swept in groups of GROUP so the
    ray arrays stay in the processor's cache, the grid of cars is built once, work that is the same for every ray
    of a pair is done once per pair, the bins' directions come from a table, and the running maximum that finds
    each ray's shadow runs only over bins holding more than one car. traffic/sensor_pool.py splits the sweep over
    processes.
    """
    s = dict(SETTINGS, **(settings or {}))
    x, y, z, yaw = (np.asarray(a, float) for a in (x, y, z, yaw))
    length, width = np.asarray(length, float), np.asarray(width, float)
    n = len(x)
    height = np.full(n, s['car_height_m']) if height is None else np.asarray(height, float)
    egos = np.arange(n) if egos is None else np.asarray(egos, int)
    egos_sorted = np.unique(egos)
    bins = int(round(2 * math.pi / math.radians(s['bin_deg'])))
    if sectors is not None and (int(sectors) < 1 or bins % int(sectors)):
        raise ValueError(f'sectors must divide the {bins} bins')
    empty = dict(ego=np.zeros(0, int), target=np.zeros(0, int), hits=np.zeros(0, int), span=np.zeros(0, int),
                 range_m=np.zeros(0), bearing=np.zeros(0), expected=np.zeros(0), rays=0)
    if sectors is not None:
        empty.update(sector_egos=egos_sorted, free_range_m=np.full((len(egos_sorted), int(sectors)), s['range_m']))
    if n < 2 or not len(egos):
        return empty
    reach = s['range_m'] + float((np.hypot(length, width) / 2.).max())
    cars = (x, y, z, yaw, length, width, height, _grid(x, y, reach))
    groups = np.array_split(egos_sorted, -(-len(egos_sorted) // GROUP))
    parts = [_sweep(cars, g, reach, s, bins, sectors) for g in groups]
    out = {k: np.concatenate([p[k] for p in parts]) for k in empty if k not in ('rays', 'sector_egos')}
    out['rays'] = int(sum(p['rays'] for p in parts))
    if sectors is not None:
        out['sector_egos'] = egos_sorted
    return out


def _sweep(cars, egos_sorted, reach_pairs, s, bins, sectors):
    """`scan` for one group of sensing car indices (sorted, unique)."""
    x, y, z, yaw, length, width, height, grid = cars
    n_sectors = 0 if sectors is None else int(sectors)
    free = np.full((len(egos_sorted), n_sectors), s['range_m'])
    none = dict(ego=np.zeros(0, int), target=np.zeros(0, int), hits=np.zeros(0, int), span=np.zeros(0, int),
                range_m=np.zeros(0), bearing=np.zeros(0), expected=np.zeros(0), rays=0, free_range_m=free)
    ego, target = _pairs(x, y, z, egos_sorted, reach_pairs, s['deck_dz_m'], grid)
    if not len(ego):
        return none
    ordered = np.argsort(ego * len(x) + target)                        # by sensing car, then seen car
    ego, target = ego[ordered], target[ordered]
    step = math.radians(s['bin_deg'])
    # the target's four corners as bearings from the sensor, relative to the bearing of its centre
    dx, dy = x[target] - x[ego], y[target] - y[ego]
    centre = np.arctan2(dy, dx)
    c, sn = np.cos(yaw[target]), np.sin(yaw[target])
    hl, hw = length[target] / 2., width[target] / 2.
    lo = np.full(len(ego), np.inf)
    hi = np.full(len(ego), -np.inf)
    for a, b in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
        cx, cy = dx + a * hl * c - b * hw * sn, dy + a * hl * sn + b * hw * c
        relative = np.arctan2(cy, cx) - centre
        relative = (relative + np.pi) % (2 * np.pi) - np.pi
        lo, hi = np.minimum(lo, relative), np.maximum(hi, relative)
    first = np.floor((centre + lo) / step).astype(np.int64)
    count = np.floor((centre + hi) / step).astype(np.int64) - first + 1
    count = np.minimum(count, bins)                   # a car right beside the sensor cannot fill more than the ring
    total = int(count.sum())
    # Rays are (pair, bin). What is the same for every ray of a pair is worked out once per pair and gathered.
    pair = np.repeat(np.arange(len(ego)), count)
    bin_index = np.arange(total) - np.repeat(np.cumsum(count) - count - first, count)
    bin_index %= bins
    angle = (np.arange(bins) + .5) * step
    rx, ry = np.cos(angle)[bin_index], np.sin(angle)[bin_index]
    # each ray against its target's rectangle, in the rectangle's frame (slab test)
    px, py = -dx * c + -dy * sn, dx * sn + -dy * c                   # the sensor in the target's frame
    ct, st = c[pair], sn[pair]
    qx, qy = rx * ct + ry * st, -rx * st + ry * ct
    del rx, ry, ct, st
    with np.errstate(divide='ignore', invalid='ignore'):
        tx1, tx2 = (-hl - px)[pair] / qx, (hl - px)[pair] / qx
        ty1, ty2 = (-hw - py)[pair] / qy, (hw - py)[pair] / qy
    near = np.maximum(np.minimum(tx1, tx2), np.minimum(ty1, ty2))
    far = np.minimum(np.maximum(tx1, tx2), np.maximum(ty1, ty2))
    del tx1, tx2, ty1, ty2, qx, qy
    hit = (far >= np.maximum(near, 0.)) & (near > 0.) & (near <= s['range_m'])
    pair, bin_index, near, far = pair[hit], bin_index[hit], near[hit], far[hit]
    span = np.bincount(pair, minlength=len(ego))
    # In each (ego, bin) the cars are taken nearest first. A nearer car hides the part of a further car that lies
    # below the line from the sensor over the nearer car's top; a roof lidar looks over a car of its own height.
    rank = np.searchsorted(egos_sorted, ego)                          # the sensing car's place in this group, per pair
    slot = rank[pair] * bins + bin_index
    index_bits = max(1, int(len(pair) - 1).bit_length())
    millimetres = np.minimum((near * 1000.).astype(np.int64), (1 << 18) - 1)
    if int(slot.max(initial=0)).bit_length() + 18 + index_bits > 62:
        raise ValueError('Too many rays for one group of sensing cars; lower GROUP')
    packed = np.sort((slot << (18 + index_bits)) | (millimetres << index_bits) | np.arange(len(pair)))
    order = packed & ((1 << index_bits) - 1)              # the rays, by (ego and bin), nearest first
    slot = packed >> (18 + index_bits)
    del packed, millimetres
    pair, reach, beyond = pair[order], np.maximum(near[order], .5), np.maximum(far[order], .5)
    eye = s['sensor_height_m']
    base = (z[target] - z[ego])[pair]                         # the seen car's road height above the sensing car's
    top = base + height[target][pair]
    # the sight line that clears this car's whole roof: over its far edge if the roof is below the sensor, over its
    # near edge if it is above
    slope = np.clip(np.where(top < eye, (top - eye) / beyond, (top - eye) / reach), -4., 4.)
    new_slot = np.r_[True, slot[1:] != slot[:-1]]
    shadow = np.full(len(slope), -np.inf)
    shared = np.flatnonzero(~new_slot)                    # rays with a nearer car in their bin: only these are shaded
    if len(shared):
        # the steepest line over the cars nearer in this bin: a running maximum within each bin, over the bins
        # that hold more than one car
        crowded = np.zeros(len(slope), bool)
        crowded[shared] = True
        crowded[shared - 1] = True
        rows = np.flatnonzero(crowded)
        group = np.cumsum(new_slot[rows])
        running = np.maximum.accumulate(slope[rows] + 10. * group) - 10. * group
        same = np.r_[False, group[1:] == group[:-1]]
        shadow[rows[same]] = running[:-1][same[1:]]
    low = np.maximum(base + s['body_bottom_m'], eye + shadow * reach)
    beams = _beams_between(low, top, reach, eye, s)
    lit = beams > 0
    hits = np.bincount(pair[lit], minlength=len(ego))
    returns = np.bincount(pair, weights=beams, minlength=len(ego))
    nearest = np.full(len(ego), np.inf)
    np.minimum.at(nearest, pair[lit], reach[lit])
    seen = hits > 0
    if n_sectors and len(slot):
        # the first ray of each bin is its nearest car surface
        starts = np.flatnonzero(new_slot)
        cell = slot[starts] // (bins // n_sectors)                  # (sensing car, sector), sorted
        bounds = np.flatnonzero(np.r_[True, cell[1:] != cell[:-1]])
        worst = np.minimum.reduceat(reach[starts], bounds)
        free.reshape(-1)[cell[bounds]] = np.minimum(worst, s['range_m'])
    return dict(ego=ego[seen], target=target[seen], hits=hits[seen], span=span[seen], range_m=nearest[seen],
                bearing=centre[seen], expected=returns[seen], rays=int(hit.size), free_range_m=free)


def _beams_between(low, high, reach, eye, s):
    """How many elevation beams land between heights `low` and `high` (relative to the road at the sensing car)
    at horizontal distance `reach`. The beams are evenly spaced from beams_deg[0] to beams_deg[1]. (v02 takes the
    arctangent of the ratio where v01 took arctan2; the two differ in the last bits only, inside the 1e-9 margin.)"""
    first, last, count = s['beams_deg'][0], s['beams_deg'][1], s['beams']
    spacing = (last - first) / (count - 1)
    lo = np.degrees(np.arctan((low - eye) / reach))
    hi = np.degrees(np.arctan((high - eye) / reach))
    k_lo = np.clip(np.ceil((lo - first) / spacing - 1e-9), 0, count)
    k_hi = np.clip(np.floor((hi - first) / spacing + 1e-9), -1, count - 1)
    return np.where(high > low, np.maximum(k_hi - k_lo + 1, 0), 0).astype(float)


@dataclass
class Detection:
    """From expected returns to a detection. `fit` values come from the RTX lidar calibration; these defaults are
    placeholders (a car is detected with 5 expected returns or more, no error) and are marked as such."""
    midpoint_returns: float = 5.     # expected returns at which half the cars are detected
    slope: float = 8.                # steepness of the detection curve on log expected returns
    returns_scale: float = 1.        # measured returns per expected return
    range_sigma_m: float = 0.        # error of the nearest-return range
    range_bias_m: float = 0.
    fitted: bool = False
    source: str = 'placeholder defaults, not fitted'
    range_slope: float = 0.          # added to the curve's logit per metre of range (0: no range term); with it,
                                     #   `midpoint_returns` is the midpoint at range 0
    hold_steps: int = 1              # a pair's detection draw is held this many steps: the lidar's misses come in
                                     #   runs (experiments/sensor_tracker_eval.py), independent draws do not
    bearing_sigma_rad: float = 0.    # error of the measured point across the line of sight, radians (v02; 0 in a
                                     #   v01 or v02 fit file: the point lies on the car's bearing exactly)
    slow_weight: float = 0.          # v02: share (a correlation) of a pair's detection draw that changes only every
    slow_steps: int = 1              #   `slow_steps` steps. The RTX lidar misses a car in long runs more often than
                                     #   draws held for `hold_steps` alone do; this keeps each pair's chance of
                                     #   detection the same and makes its misses last longer. 0: off (v01, fit v02)

    def noise(self, seed, step, ego, target):
        """Two independent standard normal draws per pair at `step` (Box-Muller on two fixed uniforms): the first
        for the range error, the second for the bearing error. Not held: a new draw every step."""
        with np.errstate(over='ignore'):
            u1 = np.maximum(_uniform(seed + 1, step, ego, target), 1e-12)
            u2 = _uniform(seed + 2, step, ego, target)
        radius = np.sqrt(-2. * np.log(u1))
        return radius * np.cos(2 * np.pi * u2), radius * np.sin(2 * np.pi * u2)

    def uniform(self, seed, step, ego, target):
        """The detection draw for each pair at `step`: a number in [0, 1) that stays the same for `hold_steps`
        steps, with each pair's blocks starting at its own step. Still fixed by the seed, the step and the two cars
        alone."""
        step = np.asarray(step, np.int64)
        held = self._block(seed + 7, step, ego, target, self.hold_steps)
        if not self.slow_weight:
            with np.errstate(over='ignore'):
                return _uniform(seed, held, ego, target)
        # a Gaussian copula: a fast part held for hold_steps and a slow part held for slow_steps, mixed, then turned
        # back into a uniform number, so the chance of detection is unchanged
        fast = _normal(seed, held, ego, target)
        slow = _normal(seed + 30, self._block(seed + 37, step, ego, target, self.slow_steps), ego, target)
        w = float(self.slow_weight)
        return _phi(w * slow + math.sqrt(max(0., 1. - w * w)) * fast)

    @staticmethod
    def _block(seed, step, ego, target, size):
        """The step's block of `size` steps, with each pair's blocks starting at its own step."""
        if size <= 1:
            return step
        with np.errstate(over='ignore'):
            phase = np.floor(_uniform(seed, 0, ego, target) * size).astype(np.int64)
        return (step + phase) // size

    def probability(self, expected, range_m=None):
        """The chance a car with this many expected returns is detected. With a fitted `range_slope` the nearest
        hit's range is needed too: at the same expected returns the RTX lidar detects fewer cars far away."""
        e = np.maximum(np.asarray(expected, float) * self.returns_scale, 1e-9)
        logit = self.slope * (np.log(e) - math.log(self.midpoint_returns))
        if self.range_slope:
            if range_m is None:
                raise ValueError('this fit has a range term: pass the range')
            logit = logit + self.range_slope * np.nan_to_num(np.asarray(range_m, float))
        return 1. / (1. + np.exp(-logit))

    def save(self, path):
        Path(path).write_text(json.dumps(asdict(self), indent=1), encoding='utf-8')

    @classmethod
    def load(cls, path):
        return cls(**json.loads(Path(path).read_text(encoding='utf-8')))


def _uniform(seed, step, ego, target):
    """A number in [0, 1) fixed by the seed, the step and the two cars, so a draw does not depend on the order or
    on which other cars are present."""
    v = (np.asarray(ego, np.uint64) * np.uint64(0x9E3779B97F4A7C15) + np.asarray(target, np.uint64)
         * np.uint64(0xC2B2AE3D27D4EB4F) + np.asarray(step, np.int64).astype(np.uint64)
         * np.uint64(0x165667B19E3779F9) + np.uint64(seed))
    v ^= v >> np.uint64(33)
    v *= np.uint64(0xFF51AFD7ED558CCD)
    v ^= v >> np.uint64(33)
    v *= np.uint64(0xC4CEB9FE1A85EC53)
    v ^= v >> np.uint64(33)
    return (v >> np.uint64(11)).astype(float) / float(1 << 53)


def _normal(seed, step, ego, target):
    """A standard normal draw fixed by the seed, the step and the two cars (Box-Muller)."""
    with np.errstate(over='ignore'):
        u1 = np.maximum(_uniform(seed + 1000, step, ego, target), 1e-12)
        u2 = _uniform(seed + 2000, step, ego, target)
    return np.sqrt(-2. * np.log(u1)) * np.cos(2 * np.pi * u2)


def _phi(z):
    """The standard normal distribution function (Abramowitz and Stegun 7.1.26, error below 2e-7), so a normal draw
    becomes a uniform one without SciPy."""
    x = np.abs(z) / math.sqrt(2.)
    t = 1. / (1. + .3275911 * x)
    erf = 1. - t * (.254829592 + t * (-.284496736 + t * (1.421413741 + t * (-1.453152027 + t * 1.061405429))))         * np.exp(-x * x)
    return np.clip(.5 * (1. + np.sign(z) * erf), 0., 1. - 1e-12)


def detect(sweep, model=None, seed=0, step=0, ids=None):
    """Which seen cars are detected, with the measured point. Returns the sweep's per-pair arrays for the detected
    pairs, plus `probability`, `measured_range_m` and `measured_bearing` (the bearing with the model's
    `bearing_sigma_rad` error; equal to `bearing` when that is 0). Arrays that are not per pair (the occlusion
    sectors) are passed through. `ids`: stable integer ids per car index for the random draws (default: the
    indices)."""
    model = model or Detection()
    expected = sweep['expected']
    p = model.probability(expected, sweep['range_m'])
    ego = sweep['ego'] if ids is None else np.asarray(ids)[sweep['ego']]
    target = sweep['target'] if ids is None else np.asarray(ids)[sweep['target']]
    with np.errstate(over='ignore'):
        keep = model.uniform(seed, step, ego, target) < p
    range_noise, bearing_noise = model.noise(seed, step, ego, target)
    out = {k: (v[keep] if k not in PER_CAR else v) for k, v in sweep.items() if isinstance(v, np.ndarray)}
    out['probability'] = p[keep]
    out['measured_range_m'] = sweep['range_m'][keep] + model.range_bias_m + model.range_sigma_m * range_noise[keep]
    out['measured_bearing'] = sweep['bearing'][keep] + model.bearing_sigma_rad * bearing_noise[keep]
    return out


PER_CAR = ('free_range_m', 'sector_egos')       # sweep outputs over the sensing cars, not over the seen pairs
