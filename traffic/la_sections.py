"""The competency rows on four parts of the LA model: row set `la-sections-01`.

The user, December 6, 2026: "remember the tests we used to run to prove competency? use the new model for a bunch of
those tests are various parts of the highway model not just one section".

The tests are the hive-mind track's merge rows (traffic/hivemind_scenarios.py: 4, 8, 12 and 16 of 16 cars ours on a
yield ramp; the end goal's marks M4 to M6) and the benchmark's dense following case (8 of 16), graded as the
benchmark grades them (experiments/hivemind_benchmark.py). Until now they ran on two merges of the LA model, Adams and
Pasadena on CA-110. This row set runs them on every merge of the model that has the environment's corridor shape
(scripts/build_la_live_corridors.py lists the rest and why they don't):

- `adams`: CA-110 southbound at the Adams on-ramp (the benchmark's own corridor);
- `pasadena`: CA-110 northbound at the Pasadena on-ramp (the benchmark's own corridor);
- `centre`: I-10 westbound in the centre, off the SE loop, down through the stacked decks (live-only corridor);
- `nwloop`: I-10 eastbound at the NW-loop exit, with the model's shortest on-ramp, 55 m (live-only corridor). The
  following case only: the benchmark's traffic generator (traffic/highway_v05_demand.write_demand) cannot start a
  car on this ramp at any seed. Its ramp lane is 37.1 m; the generator puts the first ramp car's front at least
  max(25, v^2/9 + 15) m before the ramp's end (27.6 m or more at the 10.7 to 15.1 m/s it draws there) less up to
  15 m more, and needs that front 10 m or more from the ramp's start, so at most 9.5 m is left. Its merge is
  measured in the live scene instead (documentation/live-corridors-transfer-v01.md).

The two live-only corridors were cut with the benchmark's exact builder and pass its checks; their speeds are the
benchmark corridors' (65 mph mainline, 45 mph ramp, cars capped at 60 mph). A row is built exactly as
traffic/highway_flow_rl_v12_contract.la_row builds one for the `model_exact` layout, with the corridor's own
network. The benchmark's passing case is left out: its gate has a waiver measured on the Adams road only
(experiments/v16_adams_reach.py).

Seeds 7,407,001 to 7,407,008 are new, inside the hive-mind range 7,400,001 to 7,499,999 (coordination master,
November 29, 2026); no other row set uses them.
"""
from __future__ import annotations

ROW_SET = 'la-sections-01'
SEEDS = tuple(range(7407001, 7407009))
# The learned go decision (traffic/learned_go_driver.py; the user, December 6, 2026: "option 2"): its training rows
# (merge rows only, 48 new seeds) and a confirmation set run once (every test, 8 new seeds). Neither shares a seed with
# la-sections-01 or any other row set (7,408,001 to 7,409,008, inside the hive-mind range).
TRAIN_SET, TRAIN_SEEDS = 'la-sections-train-01', tuple(range(7408001, 7408049))
CONFIRM_SET, CONFIRM_SEEDS = 'la-sections-confirm-01', tuple(range(7409001, 7409009))
TOTAL = 16
LIVE = 'outputs/live-loop/la-corridors-live-01'
# short name -> (corridor id, the case's short road name, direction, network or None for the benchmark's own)
CORRIDORS = (
    ('adams', 'la-110-sb-adams-onramp', None, None, None),
    ('pasadena', 'la-110-nb-pasadena-onramp', None, None, None),
    ('centre', 'la-10-wb-centre-onramp', 'wb-centre-model', 'I-10 westbound',
     (f'{LIVE}/la-10-wb-centre-onramp/network.net.xml',
      '7c1712208f54ea85d25c9c967d4fe1ef129b9ec650de57903f840f8bf32ac2e9')),
    ('nwloop', 'la-10-eb-nw-loop-onramp', 'eb-nwloop-model', 'I-10 eastbound',
     (f'{LIVE}/la-10-eb-nw-loop-onramp/network.net.xml',
      '7da6cb313c9dbd18c1a4f4f00c67fe0685f611e97c7130ba8fcbbf3ce38ad595')),
)
# (scenario suffix, task, density, our cars of 16, difficulty): the merge rows' shares and the following case
TESTS = (
    ('merge-4of16', 'merge', 'medium', 4, 2),
    ('merge-8of16', 'merge', 'medium', 8, 2),
    ('merge-12of16', 'merge', 'medium', 12, 2),
    ('merge-16of16', 'merge', 'medium', 16, 2),
    ('following-8of16', 'following', 'dense', 8, 2),
)


def _site(corridor, short, direction, network):
    from traffic import highway_flow_rl_v12_contract as C
    if network is None:
        return dict(C.LA_CORRIDORS_EXACT[corridor])
    return dict(short=short, direction=direction, through_lanes=3, network=network[0], network_sha256=network[1])


def row(name, test, seed):
    """One row: la_row's `model_exact` validation row for the corridor's own network."""
    from traffic import highway_flow_rl_v12_contract as C
    corridor, short, direction, network = next(c[1:] for c in CORRIDORS if c[0] == name)
    _, task, density, controlled, difficulty = next(t for t in TESTS if t[0] == test)
    site = _site(corridor, short, direction, network)
    layout = C.LAYOUTS['model_exact']
    saved = layout['corridors']
    layout['corridors'] = {corridor: site}            # la_row reads the site from the layout: this call only
    try:
        out = C.la_row((corridor, task, density, controlled, TOTAL, difficulty, 'local', 0., False, seed),
                       'validation', 'model_exact')
    finally:
        layout['corridors'] = saved
    out.update(scenario=f'{name}-{test}', hivemind={})
    return out


def tests(name):
    """The tests a corridor runs: all of them, except the NW loop's merges (see above)."""
    return tuple(t[0] for t in TESTS if name != 'nwloop' or t[1] != 'merge')


def rows(cfg=None, seeds=SEEDS, merge_only=False):
    """Every corridor, test and seed, in that order: 40 rows each on Adams, Pasadena and the centre, 8 on the NW
    loop (128 rows) for la-sections-01's seeds. `merge_only`: the merge tests alone."""
    return [row(name, test, seed) for name, *_ in CORRIDORS for test in tests(name) for seed in seeds
            if not merge_only or 'merge' in test]


def train_rows(cfg=None):
    """la-sections-train-01: the merge rows at the training seeds (3 corridors x 4 tests x 48 seeds = 576 rows)."""
    return rows(cfg, TRAIN_SEEDS, merge_only=True)


def confirm_rows(cfg=None):
    """la-sections-confirm-01: every test at the confirmation seeds (128 rows), run once."""
    return rows(cfg, CONFIRM_SEEDS)
