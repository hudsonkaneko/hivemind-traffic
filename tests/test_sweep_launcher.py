"""The sweep launcher's plan (tools/sweep_launcher/launcher.py): choices -> arms, run count, the runner's arguments."""
import importlib.util
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('sweep_launcher', ROOT / 'tools' / 'sweep_launcher' / 'launcher.py')
L = importlib.util.module_from_spec(spec)
spec.loader.exec_module(L)

REC = dict(name='pilot-80pct', cars=[1000], shares=[80], seeds=3, minutes=40, warmup=1200, jobs=14,
           drivers='baseline-v4', hivemind=True, follow=True, reroute=True, chain=False, outage=False,
           outage_pct=10, alone=False)


def plan(**change):
    return L.plan(dict(REC, **change))


def test_recommended_test_is_human_off_and_hive():
    p = plan()
    assert p['ok'] and p['arms'] == ['human', 'av-off', 'av-hive']
    assert p['runs'] == dict(human=3, av=6, total=9)
    assert p['args'] == ['--tag', 'pilot-80pct', '--totals', '1000', '--shares', '0', '80', '--seeds', '3',
                         '--arms', 'av-off', 'av-hive', '--minutes', '40', '--measure-from', '1200', '--jobs', '14',
                         '--drivers', 'baseline-v4']
    assert len(p['cells']) == 9 and p['cells'][0] == (1000, 1, 0, 'none')


def test_atlas_pilot_is_one_launch_of_660_runs():
    p = plan(name='atlas-pilot', cars=[600, 1000, 1400], shares=[10, 25, 50, 75, 100], seeds=20)
    assert p['runs'] == dict(human=60, av=600, total=660)
    assert p['args'][p['args'].index('--shares') + 1:p['args'].index('--seeds')] == ['0', '10', '25', '50', '75', '100']
    assert len(set(p['cells'])) == 660


def test_estimate_grows_with_car_count_and_never_beats_one_run():
    assert plan(cars=[600])['hours'] < plan(cars=[1000])['hours'] < plan(cars=[1400])['hours']
    assert plan(seeds=1, jobs=64)['hours'] >= (40 * L.WALL[1000] + L.SETUP_MIN) / 60.


def test_one_feature_alone_becomes_its_own_hive_arm():
    p = plan(reroute=False)
    assert p['arms'] == ['human', 'av-off', 'av-hive']
    assert p['args'][-2:] == ['--arm-spec', f'av-hive={L.AV}+{L.FOLLOW}']
    p = plan(follow=False)
    assert p['args'][-2:] == ['--arm-spec', f'av-hive={L.AV}+{L.REROUTE}']


def test_link_outage_adds_a_run_beside_the_clean_one_and_needs_close_following():
    p = plan(outage=True, outage_pct=30)
    assert p['arms'] == ['human', 'av-off', 'av-hive', 'av-hive-out30']
    assert f'av-hive-out30={L.AV}+traffic.sumo_follow:CloseFollowLink30+{L.REROUTE}' in p['args']
    assert plan(outage=True, follow=False)['arms'] == ['human', 'av-off', 'av-hive']


def test_each_feature_alone_only_when_there_are_two():
    assert plan(alone=True)['arms'] == ['human', 'av-off', 'av-hive', 'av-follow', 'av-reroute']
    assert plan(alone=True, reroute=False)['arms'] == ['human', 'av-off', 'av-hive']


def test_comparison_off_runs_humans_and_plain_avs():
    p = plan(hivemind=False, follow=False, reroute=False)
    assert p['ok'] and p['arms'] == ['human', 'av-off']


def test_chain_forming_only_where_its_layer_exists(monkeypatch):
    monkeypatch.setattr(L, 'chain_available', lambda: False)
    assert plan(chain=True)['arms'] == ['human', 'av-off', 'av-hive'] and '--arm-spec' not in plan(chain=True)['args']
    monkeypatch.setattr(L, 'chain_available', lambda: True)
    p = plan(chain=True, alone=True)
    assert p['arms'] == ['human', 'av-off', 'av-hive', 'av-follow', 'av-reroute', 'av-chain']
    assert f'av-hive={L.AV}+{L.FOLLOW}+{L.REROUTE}+{L.CHAIN}' in p['args'] and f'av-chain={L.AV}+{L.CHAIN}' in p['args']


def test_tight_following_v4_runs_beside_v3_and_only_with_its_layer(monkeypatch):
    monkeypatch.setattr(L, 'chain_available', lambda: True)
    p = plan(tight=True)
    assert p['ok'] and p['arms'] == ['human', 'av-off', 'av-hive', 'av-tight-chain']
    assert '--arm-spec' not in p['args'] and p['runs'] == dict(human=3, av=9, total=12)
    assert plan(tight=True, follow=False, reroute=False)['arms'] == ['human', 'av-off', 'av-tight-chain']
    assert plan(tight=True, hivemind=False)['arms'] == ['human', 'av-off']
    assert plan()['arms'] == ['human', 'av-off', 'av-hive']          # a saved choice without the key: v3 as before
    monkeypatch.setattr(L, 'chain_available', lambda: False)
    assert plan(tight=True)['arms'] == ['human', 'av-off', 'av-hive']


def test_link_braking_v5_runs_beside_v3_and_v4(monkeypatch):
    monkeypatch.setattr(L, 'v5_available', lambda: True)
    monkeypatch.setattr(L, 'chain_available', lambda: True)
    p = plan(tight=True, v5=True)
    assert p['ok'] and p['arms'] == ['human', 'av-off', 'av-hive', 'av-tight-chain', 'av-tight-brake-room']
    assert '--arm-spec' not in p['args'] and p['runs'] == dict(human=3, av=12, total=15)
    assert plan(v5=True, follow=False, reroute=False)['arms'] == ['human', 'av-off', 'av-tight-brake-room']
    monkeypatch.setattr(L, 'v5_available', lambda: False)
    assert plan(v5=True)['arms'] == ['human', 'av-off', 'av-hive']


def test_slow_close_up_v6_runs_beside_v5(monkeypatch):
    monkeypatch.setattr(L, 'v6_available', lambda: True)
    monkeypatch.setattr(L, 'v5_available', lambda: True)
    monkeypatch.setattr(L, 'chain_available', lambda: True)
    p = plan(tight=True, v5=True, v6=True)
    assert p['ok'] and p['arms'] == ['human', 'av-off', 'av-hive', 'av-tight-chain', 'av-tight-brake-room', 'av-v6']
    assert '--arm-spec' not in p['args'] and p['runs'] == dict(human=3, av=15, total=18)
    assert plan(v6=True, follow=False, reroute=False)['arms'] == ['human', 'av-off', 'av-v6']
    monkeypatch.setattr(L, 'v6_available', lambda: False)
    assert plan(v6=True)['arms'] == ['human', 'av-off', 'av-hive']


def test_eased_let_off_v7_runs_beside_v6(monkeypatch):
    for f in ('v7_available', 'v6_available', 'v5_available', 'chain_available'):
        monkeypatch.setattr(L, f, lambda: True)
    p = plan(tight=True, v5=True, v6=True, v7=True)
    assert p['ok'] and p['arms'] == ['human', 'av-off', 'av-hive', 'av-tight-chain', 'av-tight-brake-room', 'av-v6', 'av-v7']
    assert '--arm-spec' not in p['args'] and p['runs'] == dict(human=3, av=18, total=21)
    assert plan(v7=True, follow=False, reroute=False)['arms'] == ['human', 'av-off', 'av-v7']
    monkeypatch.setattr(L, 'v7_available', lambda: False)
    assert plan(v7=True)['arms'] == ['human', 'av-off', 'av-hive']


def test_moving_merges_v8_runs_beside_v7(monkeypatch):
    for f in ('v8_available', 'v7_available', 'v6_available', 'v5_available', 'chain_available'):
        monkeypatch.setattr(L, f, lambda: True)
    p = plan(v7=True, v8=True)
    assert p['ok'] and p['arms'] == ['human', 'av-off', 'av-hive', 'av-v7', 'av-v8']
    assert '--arm-spec' not in p['args'] and p['runs'] == dict(human=3, av=12, total=15)
    assert 'moving merges (v8)' in p['more'] and 'arm av-v8' in p['summary']
    assert plan(v8=True, follow=False, reroute=False)['arms'] == ['human', 'av-off', 'av-v8']
    monkeypatch.setattr(L, 'v8_available', lambda: False)
    assert plan(v8=True)['arms'] == ['human', 'av-off', 'av-hive']


@pytest.mark.parametrize('change, field', [
    (dict(name=''), 'nm'), (dict(name='my run: 80%'), 'nm'), (dict(name='con'), 'nm'), (dict(name='../x'), 'nm'),
    (dict(cars=[]), 'cars'), (dict(cars=[123]), 'cars'), (dict(shares=[]), 'sh'),
    (dict(seeds=0), 'sd'), (dict(seeds=2.5), 'sd'), (dict(seeds=''), 'sd'), (dict(seeds=-3), 'sd'),
    (dict(minutes=1), 'mn'), (dict(minutes=10, warmup=1200), 'wu'), (dict(warmup=-1), 'wu'),
    (dict(jobs=0), 'jb'), (dict(jobs='x'), 'jb'), (dict(follow=False, reroute=False), 'feat'),
])
def test_bad_choices_are_refused(change, field):
    p = plan(**change)
    assert not p['ok'] and field in p['errors'] and 'args' not in p


def test_arms_and_layers_are_the_runners():
    pytest.importorskip('traci')
    sys.path.insert(0, str(ROOT))
    from experiments import sumo_sweep as S
    assert (L.FOLLOW, L.REROUTE, L.BASE_ARM) == (S.FOLLOW, S.REROUTE, S.BASE)
    assert S.ARMS['av-off'] == L.AV and S.ARMS['av-hive'] == f'{L.AV}+{L.FOLLOW}+{L.REROUTE}'
    assert S.ARMS['av-follow'] == f'{L.AV}+{L.FOLLOW}' and S.ARMS['av-reroute'] == f'{L.AV}+{L.REROUTE}'
    assert L.TIGHT_ARM == S.TIGHT and S.ARMS[S.TIGHT] == (
        f'{L.AV}+traffic.sumo_follow:TightFollow+{L.REROUTE}+traffic.sumo_chain:ChainFormEase')
    assert L.V5_ARM == S.V5 and S.ARMS[S.V5] == S.ARMS[S.TIGHT] + '+traffic.sumo_link:LinkBrake+traffic.sumo_room:MergeRoom'
    assert L.V6_ARM == S.V6 and S.ARMS[S.V6] == S.ARMS[S.V5].replace('sumo_link:LinkBrake+', 'sumo_link:LinkBrakeSmooth+')
    assert L.v6_available()
    assert L.V7_ARM == S.V7 and S.ARMS[S.V7] == S.ARMS[S.V6].replace('sumo_link:LinkBrakeSmooth+', 'sumo_link:LinkBrakeEase+')
    assert L.v7_available()
    assert L.V8_ARM == S.V8 and S.ARMS[S.V8] == S.ARMS[S.V7].replace(
        'sumo_link:LinkBrakeEase+', 'sumo_merge:MergePactAll+traffic.sumo_merge:ZipperSlots+traffic.sumo_link:LinkBrakeWish+')
    assert L.v8_available()
    from traffic import sumo_link
    assert not hasattr(sumo_link, 'LinkFollow') and not hasattr(sumo_link, 'LinkFollowV2')   # the controller is not shipped
    assert all('LinkFollow' not in (v or '') for v in S.ARMS.values())
    from traffic import sumo_follow, driver_traits
    assert all(hasattr(sumo_follow, f'CloseFollowLink{k}') for k in L.OUTAGES)
    assert set(L.DRIVERS) <= set(driver_traits.sets() if hasattr(driver_traits, 'sets') else L.DRIVERS)
    assert L.cell_dir('t', 1000, 2, 80, 'av-off') == S.cell_dir('t', 1000, 2, 80, 'av-off')
    assert tuple(S.cells([600], range(1, 3), [0, 80], ['av-off', 'av-hive'])) == tuple(
        plan(cars=[600], seeds=2)['cells'])
