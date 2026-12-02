"""Decision v17-10: the runner for passing on the right (experiments/v17_overtake_right.py): its rows, its schedule
estimate and its reading."""
import json
from pathlib import Path

import pytest

from experiments import v17_overtake_right as O

ROOT = Path(__file__).resolve().parents[1]
BASELINE = ROOT / 'documentation/evidence/v17-merge/baseline/baseline.json'


def test_schedule_of_one_wave_is_the_longest_episode_or_the_canary_twice():
    assert O.schedule_seconds([5., 10., 3.], canary=2, workers=16) == 10.
    assert O.schedule_seconds([5., 5., 5.], canary=0, workers=16) == 10.


def test_schedule_keeps_the_canarys_rerun_off_its_own_worker():
    # two workers: the canary (1 s) on worker 0, a 10 s episode on worker 1; worker 0 takes the 4 s episode at 1 s,
    # then is free at 5 s but may not re-run the canary, so the re-run waits for worker 1 at 10 s
    assert O.schedule_seconds([1., 10., 4.], canary=0, workers=2) == 11.
    assert O.schedule_seconds([1., 2.], canary=0, workers=1) == 4.     # one worker: 1 + 1 (re-run) + 2


def test_schedule_runs_longest_first_after_the_canary():
    assert O.schedule_seconds([1., 4., 4., 4., 4.], canary=0, workers=2) == 9.


@pytest.mark.skipif(not BASELINE.exists(), reason='needs the merge baseline')
def test_the_i110_step_is_the_30_i110_merge_rows_with_the_six_failing_ones():
    rows = O.rows('i110')
    data = json.loads(BASELINE.read_text())
    assert len(rows) == 30 and {data['per_row'][str(r)]['case'] for r in rows} == {O.I110_CASE}
    assert set(O.TARGET_ROWS) | set(O.OTHER_I110_FAILING) <= set(rows)
    assert not any(data['per_row'][str(r)]['option_1'] for r in O.TARGET_ROWS + O.OTHER_I110_FAILING)
    assert len(O.rows('all-merges')) == 240
    with pytest.raises(ValueError):
        O.rows('pasadena')


def test_the_reading_adopts_only_all_merges_without_new_safety_events():
    clean = O.reading('all-merges', 5, [], [], 6, 4)
    assert clean['adopt'].startswith('yes') and clean['target'].startswith('5 of the 5')
    assert O.reading('all-merges', 5, [12], [], 6, 4)['adopt'].startswith('no')
    assert O.reading('all-merges', 5, [], [30], 6, 4)['adopt'].startswith('no')
    assert O.reading('i110', 5, [], [], 6, 4)['adopt'].startswith('not yet')
    assert 'rows' not in O.reading('i110', 5, [], [], 6, 4)


def test_the_option_is_the_pools_sumo_option():
    assert O.P.SUMO_OPTIONS[O.BACKGROUND] == ('--lanechange.overtake-right', 'true')
    assert O.BACKGROUND in O.P.VARIANT_BACKGROUNDS
