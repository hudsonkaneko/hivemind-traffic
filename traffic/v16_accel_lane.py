"""Plan v16's acceleration-lane roads (documentation/highway-merge-accel-lane-plan.md, step A1; decision v16-11,
"Yes, start A0-A2", November 30, 2026): the two LA corridors with an acceleration lane, and the six benchmark cases
moved onto them.

- **The roads** (scripts/build_la_10_110_corridors_accel.py, layout v3, in outputs/highway-flow-rl/v16/
  la-corridors-accel-01): today's model roads (layout v2, the model's lanes and speed limits) plus a 3.66 m lane right
  of the right lane, from where the model's ramp is one lane width out to a lane drop, with no yield line. The
  lengths come from the model's decks (step A0, documentation/evidence/v16-accel-lane/a0-measure.md). Checksums are
  pinned below; a rebuild reproduces them (tests/test_v16_accel_lane.py).
- **The cases:** each of v15's six LA cases (benchmark cases 8-13) with only its case id, network, checksum,
  geometry and visibility note changed. The id follows today's with "accel" in place of "model" and v16's prefix,
  e.g. v12-val-la-nb-pasadena-model-merge-8of16-medium becomes v16-val-la-nb-pasadena-accel-merge-8of16-medium.
  Traffic, seeds, horizons and every other field stay as they are, so the road is the only difference.
- **Not changed:** today's networks, the v12 and v14 contracts, the 3D model and every recorded result. Results on
  these roads are a separate series, never pooled with today's.
"""
from __future__ import annotations

from copy import deepcopy

from traffic import highway_flow_rl_v12_contract as v12

GEOMETRY_VERSION = 'la_10_110_corridor_v3_accel_lane'
MODEL_EXACT = v12.LAYOUTS['model_exact']['geometry_version']
OUTPUT = 'outputs/highway-flow-rl/v16/la-corridors-accel-01'
BUILDER = 'scripts/build_la_10_110_corridors_accel.py'
EVIDENCE = 'documentation/evidence/v16-accel-lane/a0-measure.md'
OLD_PREFIX, PREFIX = 'v12-val-la-', 'v16-val-la-'
# Metres from today's merge point along the right lane: where the lane starts (the model ramp one lane width out)
# and where its full width ends (step A0). SUMO's lane ends there; the 91.44 m taper is for the 3D model only.
CORRIDORS = {
    'la-110-nb-pasadena-onramp': dict(short='nb-pasadena-accel', accel_start_m=-12.46, accel_end_m=153.6,
        network=f'{OUTPUT}/la-110-nb-pasadena-onramp/network.net.xml',
        network_sha256='01623411735f5463389b5644a4f7602f0fa8381d95404cf72338d10090ced24f'),
    'la-110-sb-adams-onramp': dict(short='sb-adams-accel', accel_start_m=-35.14, accel_end_m=110.6,
        network=f'{OUTPUT}/la-110-sb-adams-onramp/network.net.xml',
        network_sha256='e7ef70bea9e2087e6c3fefb99b7d358661de13af125e22c0123a210d8a3ae641'),
}
GEOMETRY_NOTE = ('CA-110 through lanes, on-ramp and speed limits as in the LA I-10/I-110 model, plus an acceleration '
                 'lane the model does not have: 3.66 m right of the right lane from where the model ramp is one lane '
                 'width out to a lane drop (northbound 166.1 m from 12.5 m before the model merge point, southbound '
                 '145.7 m from 35.1 m before), lengths from the model decks; no yield line; model speed limits 65 mph '
                 'mainline and 45 mph ramp, vehicles capped at 60 mph; OSM-derived, ODbL')
VISIBILITY = ('no yield link: the ramp runs into the acceleration lane and cars merge by changing lanes; SUMO default '
              'sensing on the cut corridor; not surveyed sight distance')


def accel_case_id(case):
    """Today's LA case id with v16's prefix and the acceleration-lane road's short name."""
    old = v12.LA_CORRIDORS_EXACT[case['corridor']]['short']
    head = OLD_PREFIX + old + '-'
    if not case['id'].startswith(head):
        raise ValueError(f"{case['id']} is not one of today's LA model-road case ids")
    return PREFIX + CORRIDORS[case['corridor']]['short'] + '-' + case['id'][len(head):]


def accel_row(row):
    """A copy of one of today's LA model-road rows on the acceleration-lane road (only the case's road fields change)."""
    case = row['case']
    if case.get('geometry_version') != MODEL_EXACT or case.get('corridor') not in CORRIDORS:
        raise ValueError(f"{case['id']} is not on one of today's LA model roads")
    site = CORRIDORS[case['corridor']]
    moved = deepcopy(row)
    moved['case'].update(id=accel_case_id(case), network=site['network'], network_sha256=site['network_sha256'],
                         geometry_version=GEOMETRY_VERSION, geometry_note=GEOMETRY_NOTE,
                         visibility_assumption=VISIBILITY)
    return moved


def on_accel_roads(rows):
    """The rows with every LA model-road case moved onto the acceleration-lane roads; the other rows unchanged."""
    return [accel_row(row) if row['case'].get('geometry_version') == MODEL_EXACT else deepcopy(row) for row in rows]


def case_ids(cfg):
    """The six new case ids, in benchmark order (cases 8-13)."""
    from traffic import v15_benchmark
    return [accel_row(row)['case']['id'] for row in v15_benchmark.cases(cfg)
            if row['case'].get('geometry_version') == MODEL_EXACT]
