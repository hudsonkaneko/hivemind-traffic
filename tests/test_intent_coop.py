"""traffic/intent_coop.py: the priority, the queue and the helpers' speed wishes (pure), and the layer on a fake
scene (no SUMO)."""
from traffic import intent_coop as ic


def test_need_is_zero_far_from_the_split_and_full_at_it():
    far = ic.slack_s(2000., 25., 1)            # 80 s of road, one change
    assert far > ic.SETTINGS['slack_full_s'] and ic.need_s(far) == 0.
    near = ic.slack_s(75., 25., 1)             # 3 s of road, one change: no slack
    assert near == 0. and ic.need_s(near) == ic.SETTINGS['miss_cost_s']
    two = ic.slack_s(500., 25., 2)             # two changes leave less slack than one
    one = ic.slack_s(500., 25., 1)
    assert ic.need_s(two) > ic.need_s(one) > 0.


def test_queue_orders_by_need_then_slack_then_id():
    asks = [dict(car='b', need=10., slack=5.), dict(car='a', need=10., slack=5.), dict(car='c', need=40., slack=20.),
            dict(car='d', need=10., slack=2.)]
    assert [a['car'] for a in ic.order(asks)] == ['c', 'd', 'a', 'b']


def test_rear_helper_opens_a_hole_ahead_of_itself():
    s = ic.SETTINGS
    hole = ic.hole_m(25.)
    assert hole == s['car_m'] + 2 * s['min_gap_m'] + (s['gap_s'] + s['gap_front_s']) * 25.
    # close behind the car ahead at its speed: eases off, by at most ease_m_s2 a step
    wish = ic.rear_wish(25., 25., 20.)
    assert abs((25. - wish) - s['ease_m_s2'] * ic.DT) < 1e-9
    # already under_m_s below the car ahead: no further
    assert ic.rear_wish(22., 25., 20.) == 22.
    # never under the floor
    assert ic.rear_wish(5., 4., 5.) == s['floor_m_s']
    # the hole is open: it takes the speed of the car ahead, so the hole stays
    assert ic.rear_wish(25., 25., hole + 1.) == 25.
    assert ic.rear_wish(22., 25., hole + 1.) == 22. + s['pull_m_s2'] * ic.DT
    # no car ahead in sight: nothing to open
    assert ic.rear_wish(25., 25., None) is None


def test_front_helper_pulls_ahead_within_its_bounds():
    s = ic.SETTINGS
    wish = ic.front_wish(25., 25., 1., 30., 25.)
    assert wish is not None and abs((wish - 25.) - s['pull_m_s2'] * ic.DT) < 1e-9
    assert ic.front_wish(25. + s['over_m_s'], 25., 1., 30., 25.) is None      # already 5 mph over its own speed
    assert ic.front_wish(25., 25., 1., 25., 25.) is None                      # never above the lane's limit
    assert ic.front_wish(25., 25., s['min_gap_m'] + s['gap_front_s'] * 25., 30., 25.) is None   # the asker fits


# ------------------------------------------------------------------------------------------------ the layer, faked
class _Vehicle:
    def __init__(self, scene):
        self.scene, self.speeds = scene, {}

    def getNeighbors(self, car, mode):
        return self.scene['neighbours'].get((car, mode), [])

    def getPosition(self, car):
        return self.scene['xy'][car]

    def getFollower(self, car, dist):
        return self.scene['follower'].get(car, ('', -1.))

    def getLeader(self, car, dist):
        return self.scene.get('leader', {}).get(car, ('', -1.))

    def setSpeed(self, car, speed):
        self.speeds[car] = speed


class _Conn:
    def __init__(self, scene):
        self.vehicle = _Vehicle(scene)


class _Env:
    def __init__(self, scene):
        self.conn, self.states, self.time = _Conn(scene), scene['states'], 0.


class _Legs:
    def __init__(self, scene):
        self.hive, self.scene, self.counted, self.out = frozenset(scene['hive']), scene, [], None

    def lanes_ahead(self, car):
        return self.scene['best'].get(car, {})

    def count(self, car, key, n=1):
        self.counted.append((car, key))


def _state(lane, pos, speed):
    return dict(lane_id=lane, lane_position=pos, speed=speed, allowed_speed=29., distance=pos)


def _scene(hive=('ask', 'rear', 'front'), follower=None):
    # 'ask' on lane w_1 must move right (changes -1) with 100 m left; 'rear' is alongside behind it in w_0 and
    # 'front' just ahead of it in w_0; SUMO counts both as blocking
    right = ic.RIGHT
    return dict(
        hive=hive,
        states=dict(ask=_state('w_1', 100., 25.), rear=_state('w_0', 92., 25.), front=_state('w_0', 108., 25.)),
        best=dict(ask={1: dict(lane='w_1', ahead_m=100., changes=-1), 0: dict(lane='w_0', ahead_m=900., changes=0)},
                  rear={0: dict(lane='w_0', ahead_m=900., changes=0)},
                  front={0: dict(lane='w_0', ahead_m=900., changes=0)}),
        neighbours={('ask', right): [('rear', 3.)], ('ask', right | ic.LEADERS): [('front', 3.)],
                    ('ask', right | ic.BLOCKING): [('rear', 3.)], ('ask', right | ic.LEADERS | ic.BLOCKING): [('front', 3.)]},
        xy=dict(ask=(0., 0.), rear=(-8., -3.), front=(8., -3.)),
        follower=follower or {}, leader=dict(rear=('front', 11.)))


def _layer(scene, cls=ic.IntentCoop):
    return cls(_Env(scene), _Legs(scene), seed=1)


def test_blocked_asker_gets_a_rear_and_a_front_helper():
    scene = _scene()
    layer = _layer(scene)
    layer.tick()
    job = layer.jobs['ask']
    assert job['rear'] == 'rear' and job['front'] == 'front'
    speeds = layer.v.speeds
    assert speeds['rear'] < 25. and speeds['front'] > 25.          # one eases off, the other pulls ahead
    assert speeds['ask'] < 25.                                     # the asker drops back to its place behind the anchor
    assert ('ask', 'requests_made') in layer.legs.counted
    assert ('rear', 'requests_received') in layer.legs.counted


def test_regular_cars_are_never_helpers_and_radio_off_means_no_help():
    scene = _scene(hive=('ask',))
    layer = _layer(scene)
    layer.tick()
    assert not layer.jobs and not layer.v.speeds and layer.counts['refused_regular'] == 2
    silent = _layer(_scene(), ic.IntentCoopSilent)
    silent.tick()
    assert not silent.jobs and not silent.v.speeds
    assert silent.counts['asks'] == 1 and silent.counts['refused_unheard'] == 2


def test_rear_helper_does_not_ease_off_with_a_regular_car_close_behind():
    scene = _scene(follower={'rear': ('human', 10.)})
    layer = _layer(scene)
    layer.tick()
    assert layer.jobs['ask']['rear'] is None and layer.jobs['ask']['front'] == 'front'
    assert layer.counts['refused_human_behind'] == 1


def test_job_ends_and_speed_goes_back_to_sumo_when_the_asker_is_in_its_lane():
    scene = _scene()
    layer = _layer(scene)
    layer.tick()
    scene['states']['ask'] = _state('w_0', 101., 25.)             # it changed lane
    scene['best']['ask'] = {0: dict(lane='w_0', ahead_m=900., changes=0)}
    for _ in range(layer.every):
        layer.tick()
    assert not layer.jobs and not layer.helping
    assert layer.v.speeds['rear'] == -1 and layer.v.speeds['front'] == -1 and layer.v.speeds['ask'] == -1
    assert layer.counts['ended_changed'] == 1


def test_a_car_far_from_its_split_does_not_ask():
    scene = _scene()
    scene['best']['ask'][1]['ahead_m'] = 2500.
    layer = _layer(scene)
    layer.tick()
    assert not layer.jobs and layer.counts['asks'] == 0


def test_one_job_per_helper_goes_to_the_higher_need():
    scene = _scene(hive=('ask', 'ask2', 'rear'))
    scene['states']['ask2'] = _state('w_1', 95., 25.)
    scene['best']['ask2'] = {1: dict(lane='w_1', ahead_m=400., changes=-1)}      # more slack: lower need
    right = ic.RIGHT
    scene['neighbours'].update({('ask2', right): [('rear', 1.)], ('ask2', right | ic.BLOCKING): [('rear', 1.)]})
    scene['xy']['ask2'] = (-5., 0.)
    layer = _layer(scene)
    layer.tick()
    assert list(layer.jobs) == ['ask'] and layer.helping == {'rear': 'ask'}


def test_policy_request_is_bounded_not_replaced():
    s = ic.SETTINGS
    # rear: a driver that wants to speed up is held to easing off, at most ease_m_s2
    assert ic.bounded_request(0.5, 25., 24.9, 'rear', ceiling=1.) == -s['ease_m_s2']
    # rear: a driver already braking harder keeps its own request
    assert ic.bounded_request(-3., 25., 24.9, 'rear', ceiling=1.) == -3.
    # front: raised by at most pull_m_s2, never above the environment's ceiling
    assert abs(ic.bounded_request(0., 25., 25.5, 'front', ceiling=2.) - s['pull_m_s2']) < 1e-9
    assert ic.bounded_request(0., 25., 25.08, 'front', ceiling=.3) == .3
    assert ic.bounded_request(-2., 25., 25.08, 'front', ceiling=-2.) == -2.     # the ceiling says brake: it brakes


def test_asker_goes_to_its_place_behind_the_anchor():
    s = ic.SETTINGS
    # alongside the anchor: drops back, at most slot_m_s2, to at most slot_under_m_s under the anchor
    assert abs(ic.slot_wish(25., 25., -6.) - (25. - s['slot_m_s2'] * ic.DT)) < 1e-9
    assert ic.slot_wish(23., 25., -6.) == 23.
    assert ic.slot_wish(4., 3., -6.) == 4.                                     # slower than the floor: left as it is
    # in its place: the anchor's speed
    assert ic.slot_wish(25., 25., 40.) == 25.
    assert abs(ic.slot_wish(23., 25., 40.) - (23. + s['slot_m_s2'] * ic.DT)) < 1e-9


def test_a_helper_with_a_lane_change_of_its_own_does_not_help():
    scene = _scene()
    scene['best']['rear'] = {0: dict(lane='w_0', ahead_m=300., changes=1)}
    layer = _layer(scene)
    layer.tick()
    assert layer.jobs['ask']['rear'] is None and layer.counts['refused_own_window'] == 1


def test_a_helper_with_its_own_lane_change_helps_only_a_more_urgent_one():
    layer = object.__new__(ic.IntentCoop)
    layer.windows = dict(h=dict(need=20.))
    layer.s = dict(ic.SETTINGS)
    assert layer._own_first('h', 80.) and not layer._own_first('other', 80.)       # no margin: any own window comes first
    layer.s = dict(ic.POLICY_SETTINGS)
    assert not layer._own_first('h', 80.)                                         # the asker needs it 60 s more: help
    assert layer._own_first('h', 22.) and layer._own_first('h', 10.)              # as urgent, or less: its own first


def test_policy_rear_helper_with_no_anchor_eases_under_the_asker_until_the_gap_is_there():
    layer = object.__new__(ic.IntentCoopPolicy)
    layer.s = dict(ic.SETTINGS, **ic.POLICY_SETTINGS)
    job = dict(anchor=None, rear_gap=20.)
    assert layer._rear_wish(job, dict(speed=20.), dict(speed=20.), 'h', {}) == 17.
    job['rear_gap'] = 2.5 + 1.8 * 20.
    assert layer._rear_wish(job, dict(speed=20.), dict(speed=20.), 'h', {}) is None


def test_a_policy_car_wish_goes_to_the_driver_bound_and_never_to_sumo():
    layer = object.__new__(ic.IntentCoopPolicy)
    layer.wishes = {}
    layer._command('h', 17., 'rear')
    assert layer.wishes == dict(h=('rear', 17.))
    layer._command('h', 12., 'asker')
    assert layer.wishes == {}
    assert ic.IntentCoopPolicy._command is not ic.IntentCoop._command


def test_of_two_level_cars_the_more_urgent_goes_first_and_the_name_breaks_a_tie():
    assert ic.goes_first('agent_1', 40., 'agent_9', 10.) and not ic.goes_first('agent_9', 10., 'agent_1', 40.)
    assert ic.goes_first('agent_9', 20., 'agent_1', 20.) and not ic.goes_first('agent_1', 20., 'agent_9', 20.)
