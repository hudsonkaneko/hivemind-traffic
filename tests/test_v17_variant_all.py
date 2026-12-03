"""Plan v17's decision v17-7 ("Score all merges"): experiments/v17_variant_all.py's batch, cap, raise and reading. No
SUMO: the batch is built from the committed baseline (documentation/evidence/v17-merge/baseline/baseline.json)."""
import json
from pathlib import Path

import pytest

from experiments import v16_benchmark as B
from experiments import v16_pool as V
from experiments import v17_variant as VV
from experiments import v17_variant_all as A

ROOT = Path(__file__).resolve().parents[1]


def test_the_batch_is_v11_on_the_240_merge_rows_and_the_parity_row():
    batch = A.tasks()
    merges = [t for t in batch if not t.get('parity')]
    assert len(merges) == 240 and len({t['row'] for t in merges}) == 240
    assert {t['driver'] for t in merges} == {V.V11} and {t['row_set'] for t in merges} == {V.STUDY_ROW_SET}
    assert not any('background' in t for t in merges)                 # they take the batch's: the variant
    parity = [t for t in batch if t.get('parity')]
    assert parity == [dict(row_set=B.DEV, row=B.PARITY_ROW, driver=B.EXPERT_V3, parity='Phase 2 run 3',
                           background='idm')]
    data = json.loads((ROOT / 'documentation/evidence/v17-merge/baseline/baseline.json').read_text(encoding='utf-8'))
    assert sorted(t['row'] for t in merges) == sorted(int(r) for r in data['per_row'])
    assert data['merge_rows_passed'] == 225


def test_the_background_cap_and_raise():
    assert A.BACKGROUND == VV.BACKGROUND == 'eidm-cah'
    assert A.PHASE == 'v17-7' and A.PHASE != VV.PHASE and A.CAP_S == 200. and A.ALLOWANCE['seconds'] == 200.
    assert A.RAISE_S == 50. and B.STUDY_RAISE_S == 800. + 300. + A.RAISE_S + 571. + 5.5 + 15. + 571.7   # + physics plan v01's P-1
    assert A.out_dir() != VV.out_dir() and A.CONFIG != VV.CONFIG
    assert 'Score all merges' in A.AUTHORIZATION and 'experiments/v17_variant_all.py' in A.SOURCES


@pytest.mark.parametrize('changed, net, start', [
    (0, 0, 'holds'), (12, -12, 'holds'), (12, 12, 'holds'),
    (13, 0, 'the total holds'), (30, 12, 'the total holds'), (30, -12, 'the total holds'),
    (13, 13, 'depends'), (30, -13, 'depends')])
def test_the_reading_fixed_before_the_run(changed, net, start):
    assert A.reading(changed, net).startswith(start)


def test_the_committed_configuration_matches_the_batch():
    if not A.CONFIG.exists():
        pytest.skip('Not resolved yet')
    from experiments import v15_runner as R
    form = R.read_slim(A.CONFIG)
    settings = form['settings']
    assert settings['phase'] == A.PHASE and settings['step'] == A.STEP and settings['allowance'] == A.ALLOWANCE
    assert settings['backgrounds'] == dict(runs='eidm-cah', parity_row='idm')
    assert settings['workers'] <= 16 and settings['priority'] == 'below_normal'
    assert settings['charge']['expected_clock_seconds'] <= settings['charge']['seconds_left'] <= A.CAP_S
    assert settings['merge_rows']['count'] == 240 and len(settings['repeat']['rows']) == 25
