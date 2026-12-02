"""Physics plan v01, offline: the road model's vertical profile at the two physics corridors' merges, against the
Caltrans Highway Design Manual (HDM, July 1, 2020 edition, Chapter 200). Nothing is simulated or changed.

- Southbound Adams: the slope the physics server gave the controller (`grade_used`, one value per 0.1 s decision)
  along the physics car's own path, from the five saved C2 drives of plan v15's physics gap
  (outputs/highway-merge-v15/physics-gap/row*-c2/isaac/physics-log.json). Distance is speed x time.
- Northbound Pasadena (never driven in physics): the model lane graph's lanes that the corridor manifest names as the
  ramp, chained in order, and each lane of the merge way, sampled every 0.5 m. The grade is taken between two points
  3 m apart (the car's axle spacing).
- The sharpness of a grade change is given as an equivalent vertical-curve K: metres of road per 1% of grade change,
  over windows of 50 ft (15.24 m) and 200 ft (60.96 m). A parabolic vertical curve has one K throughout.

The HDM rules used (paraphrased; page numbers are the manual's):
- Index 204.4 (pp. 200-27 to 200-29): for grade changes of 2% or more at design speeds of 40 mph or more, a vertical
  curve at least 10V feet long (V in mph); otherwise at least 200 ft; no curve is needed for changes of 0.5% or
  less; grade breaks at least 50 ft apart and at most 0.5% in total within 200 ft.
- Figures 201.4 and 201.5 (pp. 200-6, 200-7) with Table 201.1 (p. 200-2): stopping sight distance S on crest and
  sag curves, L = A S^2 / 1329 (crest) and L = A S^2 / (400 + 3.5 S) (sag) in feet when S < L, so K = L / A.
- Table 204.3 (p. 200-27): freeway grades at most 3% (level), 4% (rolling) or 6% (mountainous terrain); ramp grades
  should not exceed 8% (one percent steeper on descending on-ramps and ascending off-ramps).
The design speeds are the model's posted speed limits, 65 mph mainline and 45 mph ramp (the case notes); the model
states no design speed, so that choice is this script's, not the model's.

usage: python -I experiments/physics_v01_profile.py   (writes documentation/evidence/physics-v01/road-profile.json)
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
FT = .3048
HDM = 'Caltrans Highway Design Manual, Chapter 200, July 1, 2020'
STOPPING_SIGHT_FT = {40: 300, 45: 360, 60: 580, 65: 660}        # Table 201.1, the rows used here
DESIGN_SPEED_MPH = dict(mainline=65, ramp=45)                     # the model's posted limits (case geometry notes)
WINDOWS_M = (15.24, 60.96)                                        # 50 ft and 200 ft
AXLES_M = 3.                                                       # traffic/road_grade.AMERICANO_V14 axle spacing
CREST_REACH_M = 20.                                                # how far either side of a break its grades are read
BREAK_GAP_M = 12.                                                  # same-direction steps this close form one break
MIN_STEP_PCT = .5                                                  # smallest step between decisions that starts a break
SB_DRIVES = ('row11-c2', 'row25-c2', 'row39-c2', 'row53-c2', 'row67-c2')
PHYSICS_GAP = ROOT / 'outputs/highway-merge-v15/physics-gap'
CORRIDORS = ROOT / 'outputs/highway-flow-rl/v12/la-corridors-exact-01'
LANEGRAPH = ROOT / 'highway_usd/la_10_110/lanegraph.json'
OUT = ROOT / 'documentation/evidence/physics-v01/road-profile.json'


def min_curve_ft(algebraic_difference_pct, speed_mph):
    """HDM Index 204.4's minimum vertical-curve length (feet); 0 where no curve is required."""
    a = abs(algebraic_difference_pct)
    if a <= .5:
        return 0.
    return 10. * speed_mph if a >= 2. and speed_mph >= 40 else 200.


def sight_k_m_per_pct(kind, speed_mph):
    """K (metres per 1% of grade change) for stopping sight distance, HDM Figures 201.4/201.5, valid when S < L."""
    s = STOPPING_SIGHT_FT[speed_mph]
    k_ft = s * s / 1329. if kind == 'crest' else s * s / (400. + 3.5 * s)
    return k_ft * FT


def sight_length_m(kind, algebraic_difference_pct, speed_mph):
    """Curve length for stopping sight distance (S < L form), metres."""
    return abs(algebraic_difference_pct) * sight_k_m_per_pct(kind, speed_mph)


def window_k(s, grade_pct, window_m):
    """Smallest crest and sag K over centred windows: K = window / grade change across it (metres per 1%)."""
    s, g = np.asarray(s, float), np.asarray(grade_pct, float)
    inside = (s - window_m / 2 >= s[0]) & (s + window_m / 2 <= s[-1])
    if not inside.any():
        return None
    rate = (np.interp(s + window_m / 2, s, g) - np.interp(s - window_m / 2, s, g)) / window_m
    rate = np.where(inside, rate, 0.)
    crest, sag = -rate.min(), rate.max()
    return dict(crest_k=round(1. / crest, 1) if crest > 0 else None, crest_at_m=round(float(s[np.argmin(rate)]), 1),
                sag_k=round(1. / sag, 1) if sag > 0 else None, sag_at_m=round(float(s[np.argmax(rate)]), 1))


def southbound_path(name):
    rows = json.loads((PHYSICS_GAP / name / 'isaac/physics-log.json').read_text(encoding='utf-8'))['rows']
    t = np.array([r['time'] for r in rows])
    v = np.array([r['speed'] for r in rows])
    g = np.array([r['grade_used'] for r in rows]) * 100.
    s = np.cumsum(v * np.diff(t, prepend=t[0] - .1))
    lanes = [r['lane_id'] for r in rows]
    jounce = np.array([min(r['jounce']) for r in rows])
    grounded = np.array([all(r['on_ground']) for r in rows])
    return dict(drive=name, path_m=round(float(s[-1]), 1), grade_pct=[round(float(g.min()), 2), round(float(g.max()), 2)],
                windows={f'{w:.2f} m': window_k(s, g, w) for w in WINDOWS_M},
                breaks=grade_breaks(s, g, t, v, lanes, jounce),
                decisions=len(rows), decisions_with_a_wheel_off_the_ground=int((~grounded).sum()))


def grade_breaks(s, g, t, v, lanes, jounce=None):
    """Each place the grade changes by 2% or more within CREST_REACH_M either side of a sharp step (crests and sags).

    Steps between decisions are taken largest first; one more than BREAK_GAP_M from every break of the same direction
    already taken starts a new break. Its grades are the extremes within the reach on each side; its change length
    runs from the last decision within 0.5% of the first grade to the first decision within 0.5% of the second.
    """
    step = np.diff(g)
    taken = []
    for i in np.argsort(-np.abs(step)):
        if abs(step[i]) < MIN_STEP_PCT:
            break
        c = int(i) + 1
        if any(abs(s[c] - s[k]) <= BREAK_GAP_M and np.sign(step[k - 1]) == np.sign(step[i]) for k in taken):
            continue
        taken.append(c)
    out = []
    for c in sorted(taken):
        before = (s >= s[c] - CREST_REACH_M) & (s < s[c])
        after = (s >= s[c]) & (s <= s[c] + CREST_REACH_M)
        crest = step[c - 1] < 0
        first = float(g[before].max() if crest else g[before].min())
        second = float(g[after].min() if crest else g[after].max())
        if abs(first - second) < 2.:
            continue
        near_first = np.where(before & (np.abs(g - first) <= .5))[0]
        near_second = np.where(after & (np.abs(g - second) <= .5))[0]
        item = dict(kind='crest' if crest else 'sag', time_s=round(float(t[c]), 1), lane=lanes[c],
                    speed_m_s=round(float(v[c]), 2), grade_from_pct=round(first, 2), grade_to_pct=round(second, 2),
                    algebraic_difference_pct=round(abs(first - second), 2),
                    change_length_m=round(float(s[near_second.min()] - s[near_first.max()]), 1))
        if jounce is not None:
            window = after | before
            item['least_suspension_compression_m'] = round(float(jounce[window].min()), 3)
        out.append(item)
    return out


def _lanes():
    return {lane['id']: lane for lane in json.loads(LANEGRAPH.read_text(encoding='utf-8'))['lanes']}


def lane_chain_profile(lanes, ids):
    points = []
    for lane_id in ids:
        p = [tuple(map(float, q)) for q in lanes[lane_id]['pts']]
        points += p if not points else p[1:]
    p = np.asarray(points)
    step = np.hypot(*(p[1:, :2] - p[:-1, :2]).T)
    keep = np.concatenate([[True], step > 1e-6])
    p = p[keep]
    s = np.concatenate([[0.], np.cumsum(np.hypot(*(p[1:, :2] - p[:-1, :2]).T))])
    ss = np.arange(0., s[-1], .5)
    g = (np.interp(ss + AXLES_M / 2, s, p[:, 2]) - np.interp(ss - AXLES_M / 2, s, p[:, 2])) / AXLES_M * 100.
    return dict(lanes=list(ids), length_m=round(float(s[-1]), 1), grade_pct=[round(float(g.min()), 2), round(float(g.max()), 2)],
                windows={f'{w:.2f} m': window_k(ss, g, w) for w in WINDOWS_M})


def northbound():
    manifest = json.loads((CORRIDORS / 'la-110-nb-pasadena-onramp/corridor-manifest.json').read_text(encoding='utf-8'))
    ways, lanes = manifest['lane_graph_ways'], _lanes()
    merge = sorted(k for k, lane in lanes.items() if lane['way'] in ways['downstream'])
    return dict(ramp=lane_chain_profile(lanes, ways['ramp_lanes']),
                merge_way={k: dict(index=lanes[k]['index'], **lane_chain_profile(lanes, [k])) for k in merge})


def standard():
    out = {}
    for road, mph in DESIGN_SPEED_MPH.items():
        out[road] = dict(design_speed_mph=mph, stopping_sight_ft=STOPPING_SIGHT_FT[mph],
                         crest_k_m_per_pct=round(sight_k_m_per_pct('crest', mph), 1),
                         sag_k_m_per_pct=round(sight_k_m_per_pct('sag', mph), 1),
                         min_curve_m_for_2pct_or_more=round(min_curve_ft(2., mph) * FT, 1))
    return out


def main():
    sb = [southbound_path(name) for name in SB_DRIVES]
    needs = []
    for item in sb[0]['breaks']:
        a, kind = item['algebraic_difference_pct'], item['kind']
        needs.append(dict(item, index_204_4_min_m={f'{mph} mph': round(min_curve_ft(a, mph) * FT, 1) for mph in (45, 65)},
                          sight_distance_m={f'{mph} mph': round(sight_length_m(kind, a, mph), 1) for mph in (45, 65)}))
    result = dict(
        schema='physics_v01_road_profile_v01', source=HDM, simulated=False, charged=False,
        design_speeds=dict(DESIGN_SPEED_MPH, note='the model\'s posted limits; the model states no design speed'),
        standard=standard(),
        southbound_merge_path=sb,
        southbound_row11_breaks_against_the_standard=dict(
            note='each break on row 11\'s path as one vertical curve: the lengths a standard curve of that grade '
                 'change needs, at 45 and 65 mph, beside the length the model takes',
            breaks=needs),
        northbound=northbound())
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(result, indent=1) + '\n', encoding='utf-8')
    print(json.dumps(dict(standard=result['standard'], row11=needs,
                          other_rows={d['drive']: [(b['kind'], b['time_s'], b['lane'], b['speed_m_s'],
                                                    b['algebraic_difference_pct'], b['change_length_m'],
                                                    b.get('least_suspension_compression_m')) for b in d['breaks']]
                                      for d in sb[1:]},
                          wheels_off={d['drive']: d['decisions_with_a_wheel_off_the_ground'] for d in sb},
                          nb=result['northbound']), indent=1))


if __name__ == '__main__':
    sys.exit(main())
