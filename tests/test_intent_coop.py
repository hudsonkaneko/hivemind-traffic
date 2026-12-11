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


def test_rear_helper_eases_off_within_its_bounds():
    s = ic.SETTINGS
    # alongside the asker at the same speed: eases off, by at most ease_m_s2 a step
    wish = ic.rear_wish(25., 25., -2.)
    assert wish is not None and abs((25. - wish) - s['ease_m_s2'] * ic.DT) < 1e-9
    # already under_m_s below the asker: no further
    assert ic.rear_wish(22., 25., -2.) == 22.
    # never under the floor
    assert ic.rear_wish(5., 4., -2.) == s['floor_m_s']
    # the asker fits and the gap is not closing: nothing to do
    assert ic.rear_wish(24., 25., s['min_gap_m'] + s['gap_s'] * 24. + 1.) is None
    # the asker fits but the helper is faster: comes down to the asker's speed, not below it
    wish = ic.rear_wish(25.05, 25., 40.)
    assert wish == 25.


def test_front_helper_pulls_ahead_within_its_bounds():
    s = ic.SETTINGS
    wish = ic.front_wish(25., 25., 1., limit=30.)
    assert wish is not None and abs((wish - 25.) - s['pull_m_s2'] * ic.DT) < 1e-9
    assert ic.front_wish(25. + s['over_m_s'], 25., 1., limit=30.) is None      # already 5 mph over the asker
    assert ic.front_wish(25., 25., 1., limit=25.) is None                      # never above the lane's limit
    assert ic.front_wish(25., 25., s['min_gap_m'] + s['gap_front_s'] * 25., limit=30.) is None   # the asker fits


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
        follower=follower or {})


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
    assert speeds['ask'] == 25.                                    # the asker holds its speed; its lane change is SUMO's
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
