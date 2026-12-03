from experiments import hivemind_pool as pool
from experiments import hivemind_steer as S
from traffic import hivemind_driver as H

PROFILE = [[0., 0., 15.5], [.5, 7.6, 15.], [1., 15., 14.], [1.5, 22., 14.], [2., 29., 14.]]


def test_the_planned_speed_is_read_between_points_and_held_after_the_end():
    assert S.planned_speed(PROFILE, 0.) == 15.5
    assert abs(S.planned_speed(PROFILE, .25) - 15.25) < 1e-9
    assert S.planned_speed(PROFILE, 9.) == 14.
    assert S.planned_speed(PROFILE, -1.) == 15.5


def test_the_term_slows_toward_the_plan_and_never_brakes_harder_than_the_limit():
    # at 15.5 m/s the plan wants 14.0 one second on: (14 - 15.5) / 1 = -1.5
    assert abs(S.plan_term(PROFILE, 0., 15.5) - (-1.5)) < 1e-9
    crawl = [[0., 0., 15.], [1., 10., 3.]]
    assert S.plan_term(crawl, 0., 15.) == -S.SETTINGS['brake_m_s2']
    assert S.plan_term(PROFILE, 0., 10.) > 0.               # faster than the car: compose's minimum ignores it
    assert S.plan_term(crawl, 0., 15., floor=14.) == -1.    # the gate's band: no lower than 14 m/s


def test_the_term_can_only_lower_v12s_request():
    # v12's compose takes the smallest term: a positive plan term changes nothing, a negative one can bind
    base, terms = H.compose(15., 0., 15., 2., extra=None)
    with_plan, _ = H.compose(15., 0., 15., 2., extra=dict(plan=1.5))
    assert with_plan == base
    slower, terms2 = H.compose(15., 0., 15., 2., extra=dict(plan=-1.5))
    assert slower < base and terms2['plan'] == -1.5


def test_the_driver_is_v05_with_its_own_name_and_steps():
    assert pool.STEER == S.STEER and pool.DRIVERS[S.STEER] == pool.DRIVERS[pool.V05]


class Env:
    def __init__(self):
        self.agents, self.time, self.maneuvers = ['a', 'b'], 0., {}
        self.states = dict(a=dict(speed=15.5), b=dict(speed=15.))


def make():
    driver = S.Steer.__new__(S.Steer)
    driver._steer, driver._last_named = {}, {}
    driver._steer_log = dict(plans=0, steered=0, binding=0, slowest_m_s2=None, ended_stale=0, ended_maneuver=0,
                             ended_no_plan=0, floored=0, under_floor=0, helpers_named=0, named=[])
    return driver


def test_steering_ends_when_stale_or_when_the_maneuver_starts():
    d, env = make(), Env()
    d._steer['a'] = dict(t=0., profile=PROFILE, front='f', rear='b')
    env.time = .5
    assert d._steer_term(env, 'a') is not None
    env.time = 1.2
    assert d._steer_term(env, 'a') is None and d._steer_log['ended_stale'] == 1
    d._steer['a'] = dict(t=1.2, profile=PROFILE, front='f', rear='b')
    env.maneuvers['a'] = dict(started_at=1.3)
    assert d._steer_term(env, 'a') is None and d._steer_log['ended_maneuver'] == 1


def test_the_helper_named_is_the_planned_gaps_rear_car_when_it_is_ours():
    d, env = make(), Env()
    need = dict(mode='beside', lane='l_1', eta_s=4.)
    assert d._named(env, 'a', need) is need                 # no plan: v05's group call
    d._steer['a'] = dict(t=0., profile=PROFILE, front='f', rear='b')
    named = d._named(env, 'a', need)
    assert named['helper'] == 'b' and 'helper' not in need and d._steer_log['helpers_named'] == 1
    d._named(env, 'a', need)
    assert d._steer_log['helpers_named'] == 1                # counted once per helper named
    d._steer['a']['rear'] = 'human_7'                       # a human car behind the gap is never asked
    assert d._named(env, 'a', need) is need
    assert d._named(env, 'a', None) is None


def test_the_floor_is_the_gates_reference_less_the_margin():
    d, env = make(), Env()
    assert d._band_floor(env, 'a') is None
    env._reference_targets = dict(a=dict(eligible=True, target_m_s=16.))
    assert d._band_floor(env, 'a') == 16. - S.SETTINGS['band_margin_m_s']
    env._reference_targets['a']['eligible'] = False
    assert d._band_floor(env, 'a') is None
    env._reference_targets['a'] = dict(eligible=True, target_m_s=16.)
    d._steer['a'] = dict(t=0., profile=[[0., 0., 15.5], [1., 10., 3.]], front='f', rear='b')
    assert d._steer_term(env, 'a') == (15. - 15.5) / 1. and d._steer_log['floored'] == 1
    env.states['a']['speed'] = 14.8                         # at or under the floor (15.0): not steered
    assert d._steer_term(env, 'a') is None and d._steer_log['under_floor'] == 1


def test_the_charged_step_has_its_own_phase_and_the_users_words():
    from experiments import hivemind_benchmark as B
    assert B.PHASES['st'] == 'hivemind-13' and B.ALLOWANCE['hivemind-13'] == dict(decisions=218_000, seconds=120.)
    words = B.AUTHORIZATIONS['hivemind-13']
    assert '"do 1 4 5"' in words and S.STEER in words and 'No fresh validation row and no held-out row' in words
    assert 'experiments/hivemind_steer.py' in B.SOURCES
