"""Hive-mind MAPPO plan v01, Phase 1: the cooperative driver's own pieces, the environment wrapper's guard, the
measurements, the scenarios and the pool registration. No SUMO: the integrated loop is checked by an uncharged
one-row code check (experiments/hivemind_check.py)."""
import pytest

from environments import hivemind_env as E
from environments.highway_stage1_env import acceleration_constraints
from traffic import hivemind_driver as D
from traffic import hivemind_gaps as gaps
from traffic import hivemind_scenarios as S
from traffic import v16_rule_expert_v11 as v11
from traffic import v16_rule_expert_v12 as v12
from traffic.hivemind_metrics import Measurements

ARGS = (12., 0., 20., 2.)                      # speed, measured acceleration, target, ceiling
LEADERS = [(15., 60., 0.)]


# --------------------------------------------------------------------------- the driver

def test_the_driver_is_v12_with_one_name_changed():
    """The decide code is v12's copy of v11's; only `compose` and `lane_change_ok` resolve to this module's, and
    with no agreed place in a close line the lane-change test is v3's own."""
    theirs, mine = v12.RuleExpert.v11_decide, D.RuleExpert.v11_decide
    assert mine.__code__ is theirs.__code__
    changed = {k for k in mine.__globals__ if mine.__globals__[k] is not theirs.__globals__.get(k)}
    assert changed == {'compose', 'lane_change_ok'} and mine.__globals__['compose'] is D.compose
    D._NOW.clear()
    front, rear = dict(id='a', bumper_gap_m=40., relative_speed_m_s=0.), dict(id='b', bumper_gap_m=6., relative_speed_m_s=0.)
    assert D.lane_change_ok(18., front, rear) == D.v3.lane_change_ok(18., front, rear)
    assert D.DRIVER == 'rule:hivemind-v01' and D.SETTINGS == v12.SETTINGS
    assert issubclass(D.RuleExpert, v12.RuleExpert)


def test_compose_is_v11s_unless_a_ghost_term_is_set():
    D._NOW.clear()
    assert D.compose(*ARGS, leaders=LEADERS, merge=True) == v11.compose(*ARGS, leaders=LEADERS, merge=True)
    assert D.compose(*ARGS) == v11.compose(*ARGS)
    D._NOW['extra'] = dict(ghost=-1.)
    try:
        request, terms = D.compose(*ARGS, leaders=LEADERS, extra=dict(stop_line=.5))
        assert terms['ghost'] == -1. and terms['stop_line'] == .5
        assert (request, terms) == v11.compose(*ARGS, leaders=LEADERS, extra=dict(stop_line=.5, ghost=-1.))
        assert request < v11.compose(*ARGS, leaders=LEADERS, extra=dict(stop_line=.5))[0]      # the ghost binds
    finally:
        D._NOW.clear()


def test_settings_are_checked():
    with pytest.raises(ValueError):
        D.RuleExpert(lambda: None, hive=dict(reach=250.))
    with pytest.raises(ValueError):
        D.RuleExpert(lambda: None, hive=dict(group_rule='all'))
    driver = D.RuleExpert(lambda: None, hive=dict(reach_m=150., loss=.1, seed=7, silent=['agent_3'], outage=[5, 9]))
    assert driver.channel.reach_m == 150. and driver.channel.loss == .1 and driver.channel.seed == 7
    assert driver.channel.silent == {'agent_3'} and driver.channel.outages == [(5, 9)]
    report = driver.hive_report()
    assert report['driver'] == D.DRIVER and report['tally']['calls'] == 0 and report['who_pays']['lost_s'] == 0.


def test_a_need_is_moved_on_by_its_age():
    stream = dict(mode='stream', to_point_m=100., speed=15.)
    assert D.advanced(stream, .2)['to_point_m'] == pytest.approx(97.) and D.advanced(stream, -1.) == stream
    beside = dict(mode='beside', lane='sb3_1', pos=50., to_point_m=100., speed=10.)
    moved = D.advanced(beside, .3)
    assert (moved['pos'], moved['to_point_m']) == pytest.approx((53., 100.))       # along the lane; the point with it


class Road:
    """Just enough of an environment for the driver's own helpers: our cars' states and one neighbour table."""

    def __init__(self, states, rear=None):
        self.states, self.agents, self._rear = states, [a for a in states if a.startswith('agent')], rear or {}

    def _context(self, agent):
        return dict(neighbors=dict(own=dict(front=None, rear=self._rear.get(agent))))


def test_a_beside_call_places_cars_by_the_lane_map():
    """Each car's place comes from the distance to the start of the lane the asker wants, on its own route."""
    driver = D.RuleExpert(lambda: None)
    road = Road(dict(agent_0={}, agent_1={}, agent_2={}, agent_3={}, agent_4={}))
    road.flow_contexts = dict(agent_0=dict(corridors=dict(left=dict(lane_id='sb3_1'), right=dict(lane_id=None))))
    me = dict(speed=14., length=4.8, lane_id='sb3_0', lane_position=50.)
    need = driver._beside_need(road, 'agent_0', me, 1)
    assert (need['lane'], need['pos'], need['side']) == ('sb3_1', 50., 1)
    assert need['to_point_m'] == pytest.approx(112.) and need['eta_s'] == pytest.approx(8.)
    assert driver._beside_need(road, 'agent_0', me, -1) is None                  # no lane on that side
    routes = dict(agent_1={'sb3_1': -30.},                   # in the wanted lane, 30 m along it: 20 m behind the asker
                  agent_2={'sb3_1': -80.},                   # 30 m ahead
                  agent_3={'sb3_2': -30.},                   # in another lane
                  agent_4={'sb2_1': -10., 'sb3_1': 40.})     # on the stretch before: 40 m short of the wanted lane
    driver._distances = lambda env, vehicle: routes[vehicle]
    assert driver._to_point(road, 'agent_1', need) == pytest.approx(132.)
    assert driver._to_point(road, 'agent_2', need) == pytest.approx(82.)
    assert driver._to_point(road, 'agent_3', need) is None
    assert driver._to_point(road, 'agent_4', need) == pytest.approx(202.)        # 90 m behind the asker
    assert driver._to_point(road, 'gone', need) is None
    # while the change runs, the lane named last is kept, or the car's own once it is on the next stretch of road
    road.flow_contexts['agent_0']['corridors']['left']['lane_id'] = 'sb3_2'
    assert driver._beside_need(road, 'agent_0', dict(me, lane_id='sb3_1'), 1, changing=True)['lane'] == 'sb3_1'
    assert driver._beside_need(road, 'agent_0', dict(me, lane_id='sb4_0'), 1, changing=True)['lane'] == 'sb4_0'


def test_a_human_driver_close_behind_is_noticed():
    driver = D.RuleExpert(lambda: None)
    states = dict(agent_1=dict(speed=20.), agent_2=dict(speed=20.), main_3=dict(speed=20.))
    close = dict(id='main_3', bumper_gap_m=20., relative_speed_m_s=0.)           # 1.0 s behind
    assert driver._human_behind(Road(states, dict(agent_1=close)), 'agent_1')
    assert not driver._human_behind(Road(states, dict(agent_1=dict(close, bumper_gap_m=40.))), 'agent_1')
    assert not driver._human_behind(Road(states, dict(agent_1=dict(close, id='agent_2'))), 'agent_1')
    assert not driver._human_behind(Road(states), 'agent_1')


# --------------------------------------------------------------------------- the environment's guard

def test_the_gap_table_changes_the_bound_only_for_a_pair_of_ours_and_only_when_on():
    ours = {'agent_0', 'agent_1'}
    state = dict(id='agent_0', speed=26.8, allowed_speed=40.)
    front = dict(id='agent_1', bumper_gap_m=18.6, relative_speed_m_s=0.)        # 0.6 s behind one of ours
    base = acceleration_constraints(state, front, None)
    on = dict(gaps.SETTINGS, enabled=True)
    fresh = E.pair_constraints(acceleration_constraints, lambda: ours, lambda f, l: .1, on)
    stale = E.pair_constraints(acceleration_constraints, lambda: ours, lambda f, l: None, on)
    off = E.pair_constraints(acceleration_constraints, lambda: ours, lambda f, l: .1, gaps.SETTINGS)
    assert base[1] == -4.5                                                       # today: brake as hard as it can
    assert fresh(state, front, None)[1] > 0. and stale(state, front, None)[1] > 0.
    assert off(state, front, None) == base
    human = dict(front, id='main_3')
    assert fresh(state, human, None) == base and fresh(dict(state, id='main_9'), front, None) == base
    assert fresh(state, None, None) == acceleration_constraints(state, None, None)
    bounds, ceiling = fresh(state, dict(front, bumper_gap_m=8.), None)           # under the arithmetic's floor
    assert ceiling < 0. and bounds['speed_ceiling'] == base[0]['speed_ceiling']


def test_the_environment_class_is_v14_with_the_switches_off():
    from environments.highway_flow_rl_v14_env import HighwayFlowRLV14Env
    assert issubclass(E.HivemindEnv, HighwayFlowRLV14Env)
    assert E.HivemindEnv.hive_driver is None and E.HivemindEnv.hive_gaps is None
    added = {k for k in vars(E.HivemindEnv) if not k.startswith('__') and k != '_abc_impl'}
    assert added == {'hive_driver', 'hive_gaps', '_hive_patched', '_hive_row_loss', 'reset', 'hivemind_attach',
                     'report', '_message_age', '_drive_limited',
                     # the showcase's close line: a staged scene, and status messages late or withheld for a check
                     'hive_stage', '_write_demand', '_hive_ours', '_hive_faults', '_hive_fault_log', '_hive_deliver',
                     '_advance', '_hive_release', 'hive_start',
                     # the merge into a close line: the lane change into an agreed place, tested with the line's gaps
                     '_hive_changes', '_hive_place', '_hive_place_context', '_mask', '_lane_rejection_causes',
                     '_begin_maneuver',
                     # the per-car spread background, and SUMO's read-back of its values
                     'hive_background', 'hive_spread', '_hive_check_spread',
                     'hive_lane_limits'}
    assert E.HivemindEnv._hive_row_loss is None              # no driver has changed the row's packet loss
    assert E.HivemindEnv.hive_stage is None and E.HivemindEnv._hive_faults is None     # and those are off as well
    assert E.HivemindEnv.hive_background is None and E.HivemindEnv.hive_spread is None


# --------------------------------------------------------------------------- the measurements

def test_who_pays_is_measured_from_the_states():
    m = Measurements()
    states = dict(agent_0=dict(speed=8., acceleration=0.), agent_1=dict(speed=20., acceleration=0.),
                  main_2=dict(speed=20., acceleration=0.))
    m.opened(1., 'agent_0#1', 'agent_0', 'agent_1', 'main_2', states)
    for k in range(50):                                   # 5 s: the helper 2 m/s slower, the car behind 1 m/s slower
        states = dict(agent_0=dict(speed=8. + .1 * k, acceleration=1.), agent_1=dict(speed=18., acceleration=-1.),
                      main_2=dict(speed=19., acceleration=-.4))
        m.observe(1. + .1 * k, states, ['agent_0', 'agent_1'])
    m.closed(6., 'agent_0#1', 'done')
    m.grouped(1., 'agent_0', dict(nearest=['agent_1'], relevant=['agent_1'], same=True, missed_by_nearest=[]))
    report = m.report(tally=dict(calls=1), channel=dict(counts={}))
    call = report['calls'][0]
    assert call['outcome'] == 'done' and call['seconds'] == 5.
    assert call['helper'] == dict(car='agent_1', driver='ours', speed_then_m_s=20., fell_back_m=10., lost_s=.5,
                                  hardest_m_s2=-1., decisions=50)
    assert call['behind']['driver'] == 'background' and call['behind']['lost_s'] == .25
    assert call['asker_lowest_m_s'] == 8. and call['asker_speed_m_s'] == pytest.approx(12.9)
    assert report['who_pays'] == dict(calls_measured=1, helper_lost_s=.5, behind_lost_s=.25, behind_background=1,
                                      background_lost_s=.25, lost_s=.75, hardest_helper_m_s2=-1.,
                                      hardest_behind_m_s2=-.4)
    assert report['groups'] == dict(asks=1, same=1, missed_by_nearest=0)


def test_a_call_still_running_at_the_end_is_reported_open():
    m = Measurements()
    states = dict(agent_0=dict(speed=8.), agent_1=dict(speed=20.))
    m.opened(1., 'agent_0#1', 'agent_0', 'agent_1', None, states)
    m.opened(1., 'agent_0#1', 'agent_0', 'agent_1', None, states)                # the same call twice: once
    m.observe(1.1, states, ['agent_0', 'agent_1'])
    report = m.report()
    assert [c['outcome'] for c in report['calls']] == ['open'] and report['calls'][0]['behind'] is None
    m.closed(2., 'unknown', 'done')
    assert len(m.report()['calls']) == 1


# --------------------------------------------------------------------------- the scenarios and the pool

@pytest.fixture(scope='module')
def rows():
    from traffic import highway_flow_rl_v14_contract as contract
    return S.rows(contract.build_config(24))


def test_the_first_batch_of_scenarios(rows):
    assert len(S.SCENARIOS) == 18 and len(rows) == 18 * len(S.SEEDS) == 90
    assert all(7400001 <= r['seed'] <= 7499999 for r in rows) and S.SEEDS == tuple(range(7400001, 7400006))
    assert {r['total_vehicles'] for r in rows} == {16} and {r['case']['task'] for r in rows} == {'merge'}
    assert {r['controlled_count'] for r in rows} == {4, 8, 12, 16}
    assert all(r['traffic_mode'] == 'initial' and r['communication'] == 'local' for r in rows)
    assert len({(r['scenario'], r['seed']) for r in rows}) == 90
    assert set(S.BLOCKED) == {'B1', 'B2', 'B4'}


def test_a2_is_the_same_road_and_seed_at_four_shares(rows):
    at = {share: rows[S.index(f'A2-pasadena-{share}of16', 2)] for share in (4, 8, 12)}
    at[16] = rows[S.index('A1-pasadena-16of16', 2)]
    assert {r['seed'] for r in at.values()} == {7400003}
    assert {r['case']['network_sha256'] for r in at.values()} == {at[4]['case']['network_sha256']}
    assert [at[n]['controlled_count'] for n in (4, 8, 12, 16)] == [4, 8, 12, 16]
    assert len({r['case']['id'] for r in at.values()}) == 4


def test_fault_rows_carry_their_channel_settings(rows):
    late = rows[S.index('C1-i110-8of16-loss-30-late-300ms')]
    assert late['hivemind'] == dict(loss=.3, delay_steps=4) and late['case']['id'] == 'v05-validation-i110-merge'
    assert rows[S.index('A5-i110-16of16')]['case']['id'] == 'v05-validation-i110-merge-16of16'
    assert rows[S.index('A2-adams-8of16')]['case']['id'] == 'v12-val-la-sb-adams-model-merge-8of16-medium'
    assert rows[S.index('C3-pasadena-8of16-no-messages-3s')]['hivemind'] == dict(outage=[50, 80])
    assert rows[S.index('C2-pasadena-8of16-helper-goes-silent')]['hivemind'] == dict(silence_helper_after_s=1.)
    assert rows[S.index('A5-i110-16of16')]['hivemind'] == {}
    assert set(k for r in rows for k in r['hivemind']) <= set(D.HIVE)
    with pytest.raises(ValueError):
        S.index('B1')


def test_the_pool_knows_the_new_drivers_and_rows():
    from experiments import hivemind_pool as HP
    from experiments import run_highway_flow_rl_v14 as runner14
    from experiments import v15_pool as P
    assert set(HP.DRIVERS) <= set(P.RULE_DRIVERS) and HP.ROW_SET in P.ROW_SETS
    assert 'rule:expert-v12' in P.RULE_DRIVERS                                   # plan v16's are still there
    assert P._driver is HP._driver and P._row_set is HP._row_set and runner14.env_for is HP._env_for
    assert HP.hive_settings('rule:hivemind-v01-off', dict(seed=5)) == dict(calls=False, seed=5)
    assert HP.hive_settings('rule:hivemind-v01-150m', dict(seed=5, hivemind=dict(loss=.1))) == dict(
        reach_m=150., loss=.1, seed=5)
    assert isinstance(HP._driver('rule:hivemind-v01-nearest'), D.RuleExpert)
    assert HP._driver('rule:hivemind-v01-nearest').hive['group_rule'] == 'nearest'
    assert type(HP._driver('rule:expert-v12')) is v12.RuleExpert
    task = P.Task(HP.ROW_SET, 0, 'rule:hivemind-v01')
    assert task.mode == 'validate'
    with pytest.raises(ValueError):
        P.Task(HP.ROW_SET, 0, 'rule:hivemind-v99')
