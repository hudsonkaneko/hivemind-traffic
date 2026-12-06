"""The competency rows on four parts of the LA model (traffic/la_sections.py)."""
from __future__ import annotations

import collections
from pathlib import Path

import pytest

pytest.importorskip('gymnasium')

from traffic import la_sections as S  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]


def test_the_row_set_has_forty_rows_on_three_merges_and_eight_following_rows_on_the_nw_loop():
    rows = S.rows()
    assert len(rows) == 128
    by_corridor = collections.Counter(r['scenario'].split('-', 1)[0] for r in rows)
    assert by_corridor == dict(adams=40, pasadena=40, centre=40, nwloop=8)
    assert {r['scenario'] for r in rows if r['scenario'].startswith('nwloop')} == {'nwloop-following-8of16'}
    assert {r['seed'] for r in rows} == set(range(7407001, 7407009))
    assert all(r['total_vehicles'] == 16 and r['hivemind'] == {} for r in rows)


def test_a_benchmark_corridor_row_is_the_benchmarks_own_row_for_that_case():
    from traffic.highway_flow_rl_v12_contract import la_row
    mine = S.row('adams', 'merge-8of16', 7407003)
    theirs = la_row(('la-110-sb-adams-onramp', 'merge', 'medium', 8, 16, 2, 'local', 0., False, 7407003),
                    'validation', 'model_exact')
    assert {k: v for k, v in mine.items() if k not in ('scenario', 'hivemind')} == theirs


def test_a_live_only_corridor_row_uses_its_own_network_and_leaves_the_benchmark_layout_alone():
    from traffic import highway_flow_rl_v12_contract as C
    before = dict(C.LAYOUTS['model_exact']['corridors'])
    row = S.row('centre', 'merge-16of16', 7407001)
    assert C.LAYOUTS['model_exact']['corridors'] == before
    assert row['case']['id'] == 'v12-val-la-wb-centre-model-merge-16of16-medium'
    assert row['case']['network'].endswith('la-10-wb-centre-onramp/network.net.xml')
    assert row['case']['speed_limit_mph'] == 65 and row['controlled_count'] == 16


def test_the_live_corridor_digests_match_the_built_networks_when_present():
    from traffic.highway_smooth_contract import file_digest
    for name, corridor, short, direction, network in S.CORRIDORS:
        if network is None:
            continue
        path = ROOT / network[0]
        if not path.is_file():
            pytest.skip('live corridors not built in this checkout (scripts/build_la_live_corridors.py)')
        assert file_digest(path) == network[1], name


def test_the_seeds_are_not_used_by_another_hivemind_row_set():
    from traffic import hivemind_scenarios as H
    used = set(H.SEEDS) | {s for groups in H.MORE.values() for _, seeds in groups for s in seeds}
    used |= {seed for *_, seed, _ in H.STAGES}
    assert not used & set(S.SEEDS)
    assert H.SECTIONS_SET == S.ROW_SET and S.ROW_SET in H.ROW_SETS
