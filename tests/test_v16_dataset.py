"""Plan v16 study data: the dataset builder's case features, splits and data dictionary (experiments/v16_dataset.py)."""
from experiments import v16_dataset as V

CASES = {
    'v05-validation-i110-merge': ('i110', 'merge'),
    'v05-validation-i110-following': ('i110', 'following'),
    'v05-val-0-cruise': ('synthetic', 'cruise'),
    'v05-val-0-passing': ('synthetic', 'passing'),
    'v02-development-60mph-cruise': ('synthetic', 'cruise'),
    'ramp-eval-train-2-lane-ramp120-ramp-started': ('ramp', 'merge'),
    'ramp-eval-validation-2-lane-ramp180-ramp-started': ('ramp', 'merge'),
    'ramp-eval-validation-4-lane-ramp180-ramp-started': ('ramp', 'merge'),
    'v12-val-la-nb-pasadena-model-merge-focused-1of16-medium': ('la_pasadena_nb', 'merge'),
    'v12-val-la-nb-pasadena-model-merge-8of16-medium': ('la_pasadena_nb', 'merge'),
    'v12-val-la-nb-pasadena-model-following-8of16-dense': ('la_pasadena_nb', 'following'),
    'v12-val-la-sb-adams-model-merge-8of16-medium': ('la_adams_sb', 'merge'),
    'v12-val-la-sb-adams-model-merge-focused-1of16-medium': ('la_adams_sb', 'merge'),
    'v12-val-la-sb-adams-model-passing-4of16-medium': ('la_adams_sb', 'passing'),
}


def test_every_case_gets_its_road_and_scenario():
    for case, (road, scenario) in CASES.items():
        got = V.case_features(case)
        assert (got['road'], got['scenario']) == (road, scenario), case
    ramp = V.case_features('ramp-eval-validation-4-lane-ramp180-ramp-started')
    assert (ramp['lanes'], ramp['ramp_m']) == (4, 180)
    focused = V.case_features('v12-val-la-nb-pasadena-model-merge-focused-1of16-medium')
    assert (focused['focused'], focused['controlled_of_16'], focused['density_label']) == (1, 1, 'medium')


def test_splits_keep_held_out_and_study_rows_apart():
    assert V.split_of('v15-development') == V.split_of('v16-development-d') == 'development'
    assert V.split_of('v16-held-out') == V.split_of('v16-held-out-4') == 'held_out'
    assert V.split_of('v16-study') == 'study'


def test_helpers_and_the_dictionary():
    assert V.run_lengths([True, True, False, True]) == 2
    assert V.num(True) == 1 and V.num(float('nan')) == '' and V.num(None) == '' and V.num(1.23456, 2) == 1.23
    cols = ['step', 'rebaselined_pass', 'events_cut_ins', 'fail_passing', 'fail_incomplete_primary_horizon']
    assert 'UNDESCRIBED' not in V.describe('episodes', cols).values()
    assert 'UNDESCRIBED' not in V.describe('route_cars', ['check_headway', 'route_passed']).values()
    assert V.describe('merge_cars', ['no_such_column'])['no_such_column'] == 'UNDESCRIBED'
