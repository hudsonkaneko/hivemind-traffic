"""The learned driver's hook, inputs and fit (traffic/learned_driver.py): no SUMO here."""
import numpy as np
import pytest

from traffic import learned_driver as L


class _Env:
    def __init__(self):
        self.time, self.states = 0., {}
        self.graph = type('G', (), dict(yield_entries={'ramp_0'}))()


class _Driver:
    """Stands in for the rule driver: its request is twice the car's number, and it counts its calls."""

    def __init__(self):
        self.calls = []

    def decide(self, env, agent, ceiling):
        self.calls.append(agent)
        number = int(agent.rsplit('_', 1)[-1])
        return 2. * number - 1., 0, dict(terms=dict(idm=2. * number - 1., free=3., ramp=5.))


def _network(request, lane_scores=(0., 1., 0.), inputs='plain'):
    """A network with no hidden layer that answers the same for any input."""
    size = L.input_size(inputs)
    weight = np.zeros((size, 4), np.float32)
    bias = np.array([request / L.SCALE, *lane_scores], np.float32)
    return L.Network([(weight, bias)], dict(inputs=inputs, mean=[0.] * size, std=[1.] * size))


def _observation(right=0., left=0.):
    o = np.zeros(L.OBSERVATION, np.float32)
    o[30], o[31], o[32] = right, 1., left
    return o


def test_input_sizes_and_the_fields_left_out():
    assert L.input_size('plain') == 119 and L.input_size('full') == 121 and L.input_size('history') == 363
    o = np.arange(L.OBSERVATION, dtype=np.float32)
    plain = L.features(o, [], 'plain')
    assert 1. not in plain and 5. not in plain and plain[0] == 0. and plain[1] == 2.
    past = [o + 100. * k for k in range(1, 11)]                # the oldest first
    history = L.features(o, past, 'history')
    assert history[121] == past[-5][0] and history[242] == past[-10][0]
    assert np.array_equal(L.features(o, [], 'history')[121:242], o)     # no past yet: the current one stands in


def test_recording_does_not_change_what_the_rule_driver_answers():
    env, driver = _Env(), _Driver()
    env.states = {'agent_3': dict(speed=12., lane_id='ramp_0')}
    plain = driver.decide(env, 'agent_3', 1.)
    hook = L.Hook(driver, lambda agent: _observation())
    assert driver.decide(env, 'agent_3', 1.) == plain
    assert hook.count == dict(decisions=1, network=0, lane_differs=0)
    assert hook.rows['request'] == [5.] and hook.rows['give_way'] == [True] and hook.rows['driven'] == [False]
    assert hook.term_names[hook.rows['term'][0]] == 'free'     # the lowest term of the three
    assert hook.rows['wanted'] == [3.] or hook.rows['wanted'] == [2.]   # that term, inside the rule driver's limits
    hook.release()
    assert driver.decide(env, 'agent_3', 1.) == plain and len(hook.rows['request']) == 1


def test_the_network_drives_only_the_cars_chosen_and_the_rule_driver_is_still_asked():
    env, driver = _Env(), _Driver()
    env.states = {f'agent_{i}': dict(speed=10., lane_id='main_0') for i in range(3)}
    hook = L.Hook(driver, lambda agent: _observation(), network=_network(-2.), cars=['agent_1'])
    answers = {agent: driver.decide(env, agent, 1.) for agent in env.states}
    assert answers['agent_0'][0] == -1. and answers['agent_2'][0] == 3.
    assert answers['agent_1'][0] == pytest.approx(-2.) and answers['agent_1'][2]['learned']['rule_request'] == 1.
    assert driver.calls == ['agent_0', 'agent_1', 'agent_2']       # every car: the messages stay the rule driver's
    assert hook.rows['request'] == [-1., 1., 3.] and hook.rows['driven'] == [False, True, False]
    assert hook.rows['applied'] == pytest.approx([-1., -2., 3.])
    driver._last_request = {}
    driver.decide(env, 'agent_1', 1.)
    driver.decide(env, 'agent_0', 1.)
    assert driver._last_request == {'agent_1': (0., pytest.approx(-2.))}      # only the car the network drove


def test_a_lane_move_the_observation_does_not_allow_is_not_asked_for():
    network = _network(0., lane_scores=(5., 1., 3.))
    x = np.zeros(L.input_size('plain'), np.float32)
    assert network.decide(x, _observation(right=1.))[1] == -1
    assert network.decide(x, _observation(right=0., left=1.))[1] == 1
    assert network.decide(x, _observation())[1] == 0
    assert network.decide(x, _observation())[0] == 0.
    assert _network(99.).decide(x, _observation())[0] == L.SCALE        # the request stays inside the action range


def test_mixing_gives_the_network_its_share_in_segments():
    env, driver = _Env(), _Driver()
    env.states = {'agent_0': dict(speed=10., lane_id='main_0')}
    hook = L.Hook(driver, lambda agent: _observation(), network=_network(-2.), probability=.7, seed=4)
    for step in range(2000):
        env.time = step * .1
        driver.decide(env, 'agent_0', 1.)
    driven = np.array(hook.rows['driven'])
    assert .6 < driven.mean() < .8
    switches = np.flatnonzero(driven[1:] != driven[:-1]) + 1
    assert (switches % L.MIXING['segment_decisions'] == 0).all()


def test_the_nearest_cars_are_kept_in_the_cars_own_frame():
    env, driver = _Env(), _Driver()
    env.states = {'agent_0': dict(speed=10., lane_id='main_0', x=0., y=0.),
                  'agent_1': dict(speed=12., lane_id='main_0', x=0., y=30.),
                  'sumo_7': dict(speed=8., lane_id='main_1', x=-4., y=10.),
                  'sumo_9': dict(speed=8., lane_id='main_1', x=900., y=0.)}
    hook = L.Hook(driver, lambda agent: _observation(), near=True)
    driver.decide(env, 'agent_0', 1.)
    env.states['agent_0'].update(y=1.)                     # it moved north: north is now ahead
    env.time = .1
    driver.decide(env, 'agent_0', 1.)
    near = hook.rows['near'][-1]
    assert near[0].tolist() == pytest.approx([9., 4., 8., 0.])       # the SUMO car: 9 m ahead, 4 m to the left
    assert near[1].tolist() == pytest.approx([29., 0., 12., 1.])     # the policy car ahead
    assert not near[2:].any()                                        # the car 900 m away is not kept
    o = _observation()
    x = L.features(o, [], 'near', near)
    assert len(x) == L.input_size('near') == 363 + 96 and x[363:367].tolist() == pytest.approx([9., 4., 8., 0.])
    hook.release()
    net = _network(-1., inputs='near')
    driving = L.Hook(driver, lambda agent: o, network=net)          # a network that uses them has them kept
    assert driving.near
    env.time = .2
    driver.decide(env, 'agent_0', 1.)
    env.states['agent_0'].update(y=2.)
    env.states['sumo_7'].update(y=11.)
    env.time = .3
    assert driver.decide(env, 'agent_0', 1.)[0] == pytest.approx(-1.)
    assert driving.rows['near'][1][0].tolist() == pytest.approx([9., 4., 8., 0.])


def test_the_road_ahead_holds_the_slowest_car_by_band_and_the_cars_merging():
    env, driver = _Env(), _Driver()
    env.states = {'agent_0': dict(speed=20., lane_id='main_0', lane_position=100., x=0., y=0.),
                  'sumo_1': dict(speed=12., lane_id='main_1', lane_position=160., x=3., y=60.),     # ahead, other lane
                  'sumo_2': dict(speed=9., lane_id='next_0', lane_position=10., x=0., y=210.),     # ahead, next lane
                  'agent_3': dict(speed=15., lane_id='ramp_0', lane_position=40., x=30., y=120., acceleration=-1.),   # merging
                  'sumo_4': dict(speed=25., lane_id='main_0', lane_position=40., x=0., y=-60.)}     # behind
    ways = dict(agent_0=dict(main_0=-100., main_1=-100., next_0=200.), agent_3=dict(ramp_0=-40., next_0=60.),
                sumo_1={}, sumo_2={}, sumo_4={})
    driver._distances = lambda env, vehicle: ways[vehicle]
    hook = L.Hook(driver, lambda agent: _observation(), road=True)
    driver.decide(env, 'agent_0', 1.)
    road = hook.rows['road'][0]
    assert len(road) == L.ROAD_SIZE == 28
    assert road[:10].tolist() == pytest.approx([0., 1., 1., 12. / 30., 0., 1., 0., 1., 1., 9. / 30.])
    assert road[10:16].tolist() == pytest.approx([1., 200. / 250., 60. / 250., 15. / 30., 1., -2.])
    assert not road[16:].any()
    assert len(L.features(_observation(), [], 'road', road=road)) == L.input_size('road') == 363 + 28
    driver._planned_order = lambda env, a, b: 'agent_3'           # the ramp car's plan puts it first
    driver._ramp_plan = dict(agent_3=dict(t=env.time, T=4., vf=12., speed=15.))
    env._v14_cache = dict(agent_0=dict(target=dict(eligible=True, target_m_s=24.)))
    whole = L.Hook(driver, lambda agent: _observation(), scene=True)
    driver.decide(env, 'agent_0', 1.)
    scene, extra = whole.rows['scene'][0], whole.rows['extra'][0]
    assert len(scene) == L.SCENE_SIZE == 10 + 8 * 32 and scene[:10].tolist() == road[:10].tolist()
    assert scene[10:18].tolist() == pytest.approx([1., 55. / 250., 1., 12. / 30., 0., 0., 0., 0.])   # 60 m less length
    assert scene[18:26].tolist() == pytest.approx([1., 205. / 250., 1., 9. / 30., 0., 0., 0., 0.])
    assert scene[26:34].tolist() == pytest.approx(list(L.NO_CAR))
    assert scene[202:210].tolist() == pytest.approx([1., 200. / 250., 60. / 250., 15. / 30., 1., -2., -1. / 4.5, 1.])
    assert len(extra) == L.EXTRA_SIZE == 4 * 32 + 16 and not extra[:96].any()
    assert extra[96:100].tolist() == pytest.approx([1., 0., .4, 12. / 30.], abs=1e-6)       # the ramp car's plan
    assert extra[128:132].tolist() == pytest.approx([1., 24. / 30., 1., 1.], abs=1e-6)     # target, allowed, posted
    assert extra[132:135].tolist() == pytest.approx([1., 200. / 250., 1.], abs=1e-6)       # the next lane on its way
    driver._curve_points = lambda env, agent, state: [(20., .01), (22., .004), (140., .02), (400., .5)]
    bent = L.Hook(driver, lambda agent: _observation(), scene=True)
    driver.decide(env, 'agent_0', 1.)
    curves = bent.rows['curves'][0]
    assert curves[:7].tolist() == pytest.approx([0., .5, 0., 0., 0., 0., 1.]) and len(curves) == L.CURVE_SIZE
    ten = L.features(_observation(), [], 'scene10', scene=scene, extra=extra, curves=curves)
    assert len(ten) == L.input_size('scene10') == L.input_size('scene9') + 7 and ten[-7:].tolist() == curves[:7].tolist()
    twelve = L.features(_observation(), [], 'scene12', scene=scene, extra=extra, curves=curves)
    assert len(twelve) == L.input_size('scene12') == L.input_size('scene9') + 8 + 7
    own = _observation()[0] * L.SPEED_UNIT
    assert twelve[-7:-4].tolist() == pytest.approx(
        np.clip([24. - own, 30. * curves[7] - own, min(24., 30. * curves[7]) - own], -2., 2.) / 2., abs=2e-3)
    driver.ramp = dict(conflict_m=5.)
    driver._ramp_lane = {'agent_0': 'main_0'}
    driver._ramp_plan['agent_0'] = dict(t=1., T=4., vf=20., lane='main_0', firm=True)
    driver._distances = lambda env, agent: {'main_0': 105.}
    driver._yield_at = {}
    planned = L.Hook(driver, lambda agent: _observation(), scene=True)
    driver.decide(env, 'agent_0', 1.)
    own = planned.rows['own'][0]
    speed = env.states['agent_0']['speed']
    assert len(own) == L.OWN_SIZE and own[:3].tolist() == pytest.approx([1., .4, 1.])
    assert own[5:11].tolist() == pytest.approx([1., 0., .4, 1., 20. / 30., 1.])
    assert own[11] == pytest.approx(np.clip(2. * (100. - speed * 4.) / 16., -3., 3.) / 4.5, abs=1e-5)
    assert own[12:].tolist() == [0.] * 9
    driver._ramp_plan['agent_9'] = dict(t=1., T=3., vf=15., lane='main_0')
    driver._yield_at = {'agent_0': (env.time, env.time + 6., 'agent_9')}
    driver.decide(env, 'agent_0', 1.)
    asked = planned.rows['own'][1]
    assert asked[12:15].tolist() == pytest.approx([1., .6, .4]) and asked[19] == pytest.approx(.5)
    assert asked[15] == pytest.approx(np.clip(2. * (100. - speed * 6.) / 36., -3., 3.) / 4.5, abs=1e-5)
    del driver._ramp_plan['agent_9']
    driver._yield_at = {}
    thirteen = L.features(_observation(), [], 'scene13', scene=scene, extra=extra, curves=curves, own=own)
    assert len(thirteen) == L.input_size('scene13') == L.input_size('scene12') + L.OWN_SIZE
    del driver._ramp_plan['agent_0']
    nine = L.features(_observation(), [], 'scene9', scene=scene, extra=extra)
    assert len(nine) == L.input_size('scene9') == 363 + 10 + 8 * 14 + 4 * 14 + 16
    assert nine[-16:-12].tolist() == pytest.approx([1., 24. / 30., 1., 1.], abs=1e-6)
    part = L.features(_observation(), [], 'scene', scene=scene)
    assert len(part) == L.input_size('scene') == 363 + 10 + 8 * 10
    assert part[363 + 10 + 48:363 + 10 + 56].tolist() == pytest.approx(scene[202:210].tolist())


def test_each_car_is_shown_the_cars_in_the_states_it_is_decided_from():
    """The loop scene hands the driver a separate nearby set of states for each car within one step."""
    env, driver = _Env(), _Driver()
    hook = L.Hook(driver, lambda agent: _observation(), near=True)
    first = {'agent_0': dict(speed=10., lane_id='a_0', x=0., y=0.), 'sumo_1': dict(speed=9., lane_id='a_0', x=0., y=20.)}
    second = {'agent_1': dict(speed=10., lane_id='b_0', x=5000., y=0.),
              'sumo_2': dict(speed=9., lane_id='b_0', x=5000., y=20.)}
    env.states = first
    assert hook._nearby(env, 0., 0., 100.) == ['agent_0', 'sumo_1']
    env.states = second                                    # same time, the next car's surroundings
    assert hook._nearby(env, 5000., 0., 100.) == ['agent_1', 'sumo_2']
    env.states = first
    assert hook._nearby(env, 0., 0., 100.) == ['agent_0', 'sumo_1']


def test_the_merge_inputs_count_room_as_the_rule_driver_does():
    scene = np.tile(np.asarray(L.NO_CAR, np.float32), L.SCENE['way'] + L.SCENE['merging'])
    scene = np.concatenate([np.tile((0., 1.), L.SCENE_BANDS // 2).astype(np.float32), scene])
    a = L.SCENE_BANDS + L.SCENE_ROW * L.SCENE['way']
    scene[a:a + L.SCENE_ROW] = (1., 60. / 250., 54. / 250., 9. / 30., 0., -.12, 0., 0.)   # 6 m nearer the shared lane
    part = L.merge_part(scene, 11., 55., (8, 6))
    assert part.shape == (1 + L.MERGE_ROW * 6 + 5,) and L.input_size('scene14') == L.input_size('scene13') + 42
    assert part[0] == pytest.approx(55. / 50.)
    lead, left, their_left, closing, room, zone = part[1:7]
    assert lead == pytest.approx(.6, abs=.01) and left == pytest.approx(.25, abs=.01)
    assert their_left == pytest.approx(-.05, abs=.01) and closing == pytest.approx(.4, abs=.01)
    assert room == pytest.approx((6. - 5. + 5.) / 10., abs=.01)        # their lead less a car, plus the road left
    assert zone == pytest.approx((55. + 22. - 60.) / 10., abs=.01)     # both inside the zone: positive
    assert not part[7:37].any()                                        # rows with no car
    assert part[37:].tolist() == pytest.approx([1., .6, .4, 0., 0.], abs=.01)   # the car leaving least room
    far = L.merge_part(scene, 11., 16., (8, 6))                        # the same cars at a merge that starts later
    assert far[5] == pytest.approx(3.) and far[6] == pytest.approx(-2.)      # 45 m of room (shown as 30 at most); outside the zone
    assert far[37:].tolist() == [0., 3., 0., 0., 0.]                    # so no car to make room for
    many = L.merge_part(np.stack([scene, scene]), np.array([11., 11.]), np.array([55., 16.]), (8, 6))
    assert np.allclose(many[0], part) and np.allclose(many[1], far)
    empty = scene.copy()
    empty[a:a + L.SCENE_ROW] = L.NO_CAR
    none = L.merge_part(empty, 11., np.nan, (8, 6))                    # no merging car: the distance is not needed
    assert none.tolist() == [0.] * 37 + [0., 3., 0., 0., 0.] and np.isnan(L.merge_part(scene, 11., np.nan, (8, 6))).any()
    data = dict(term=np.array([0, 1, 1]), lane=np.zeros(3, np.int8), give_way=np.zeros(3, bool),
                term_names=np.array(['idm', 'side']), wanted=np.array([-3., -3., 0.], np.float32))
    assert L.weights(data, 10., 3.)[0].tolist() == [1., 30., 10.] and L.weights(data, 10.)[0].tolist() == [1., 10., 10.]
    assert L.weights(data, 10., 3., 0.)[0].tolist() == [1., 30., 30.]      # the line the urgent weight starts at


def test_a_car_put_back_on_the_road_starts_without_a_past():
    env, driver = _Env(), _Driver()
    env.states = {'agent_0': dict(speed=10., lane_id='main_0')}
    hook = L.Hook(driver, lambda agent: _observation())
    for step in range(5):
        env.time = step * .1
        driver.decide(env, 'agent_0', 1.)
    assert len(hook._past['agent_0']) == 5
    env.time = 9.
    driver.decide(env, 'agent_0', 1.)
    assert len(hook._past['agent_0']) == 1


def test_the_fit_reads_the_same_inputs_the_hook_gives_and_learns_a_simple_rule(tmp_path):
    rng = np.random.default_rng(0)
    n = 2000
    x = rng.uniform(-1., 1., (n, L.OBSERVATION)).astype(np.float32)
    x[:, 30], x[:, 31], x[:, 32] = 0., 1., 0.
    request = (2. * x[:, 0] - 1.5 * x[:, 7]).astype(np.float32)
    car = np.repeat(np.arange(2), n // 2).astype(np.int16)
    t = np.tile(np.arange(n // 2) * .1, 2).astype(np.float32)
    path = tmp_path / 'samples.npz'
    np.savez(path, x=x, request=request, lane=np.zeros(n, np.int8), term=np.zeros(n, np.int8), car=car, t=t,
             driven=np.zeros(n, bool), applied=request, applied_lane=np.zeros(n, np.int8),
             speed=np.zeros(n, np.float32), give_way=np.zeros(n, bool))
    data = np.load(path)
    window = L.windows(data, 'history')
    assert np.array_equal(window[30], L.features(x[30], list(x[20:30]), 'history'))
    assert np.array_equal(window[1003][121:242], x[1003])     # the car's third row: nothing 0.5 s earlier
    network = L.fit([path], tmp_path / 'net.npz', inputs='plain', epochs=20, batch=64, target='request',
                    log=lambda text: None)
    again = L.Network.load(tmp_path / 'net.npz')
    assert L.score(again, [path])['all']['explained'] > .8
    assert network.meta['samples'] == n and again.inputs == 'plain'
    change = L.fit([path], None, inputs='full', epochs=20, batch=64, log=lambda text: None)
    assert change.target == 'change' and L.score(change, [path])['all']['explained'] > .8
    one = change.decide(L.features(x[7], [], 'full'), x[7])[0]
    assert one == pytest.approx(float(L.score(change, [path]) and change.requests(x[7:8], x[7:8])[0][0]), abs=1e-5)
    want = np.clip(3. * x[:, 2] - 1., *L.WANTED_RANGE).astype(np.float32)
    own = L.SCALE * x[:, 1]
    stepped = np.clip(want, own - L.BAND, own + L.BAND).astype(np.float32)       # a request that needs the wanted value
    np.savez(tmp_path / 'two.npz', x=x, request=stepped, lane=np.zeros(n, np.int8), term=np.zeros(n, np.int8), car=car,
             t=t, driven=np.zeros(n, bool), applied=stepped, applied_lane=np.zeros(n, np.int8),
             speed=np.zeros(n, np.float32), give_way=np.zeros(n, bool), wanted=want,
             terms=np.c_[want, np.full((n, len(L.TERM_COLUMNS) - 1), np.nan, np.float32)])
    two = L.fit([tmp_path / 'two.npz'], tmp_path / 'two-net.npz', inputs='full', epochs=20, batch=64, wanted=True,
                aux=.5, ceiling=True, log=lambda text: None)
    two = L.Network.load(tmp_path / 'two-net.npz')
    assert two.meta['stage_ceiling'] and two.layers[0][0].shape[0] == L.input_size('full') + 3
    assert two.first and L.score(two, [tmp_path / 'two.npz'])['all']['wanted_mean_abs_error_m_s2'] < .3
    assert L.wanted_of(dict(terms=dict(a=-9., b=1.))) == -4.5 and np.isnan(L.wanted_of({}))
    weight, event = L.weights(dict(term=np.array([0, L.TERMS.index('ramp')]), lane=np.array([0, 0]),
                                   give_way=np.array([False, False])))
    assert weight.tolist() == [1., 5.] and event.tolist() == [False, True]


class _Graph:
    """Four entries: a true give-way lane, a zipper, a guarded give-way lane, and one with no conflict point."""
    yield_entries = {'give_0': dict(target='main_0', via=':j_0_0', zipper=False),
                     'zip_0': dict(target='main_1', via=':z_0_0', zipper=True),
                     'held_0': dict(target='main_2', via=':h_0_0', zipper=False),
                     'lone_0': dict(target='main_3', via=':l_0_0', zipper=False)}
    conflict_m = {'main_0': 6., 'main_1': 20., 'main_2': 6.}
    guarded = {'held_0': 0., ':h_0_0': 0., 'feeder_0': 300.}


def test_the_hand_back_zone_is_the_true_give_way_lanes_and_their_junction_lanes():
    assert L.hand_back_lanes(_Graph()) == {'give_0', ':j_0_0'}
    assert L.hand_back_lanes(_Env().graph) == frozenset() and L.hand_back_lanes(None) == frozenset()

    class Unmarked:                                           # the benchmark's graphs do not mark zippers
        yield_entries = {'ramp_0': dict(target='main_0', via=':j_0_0')}
        conflict_m = {'main_0': 6.}
    assert L.hand_back_lanes(Unmarked()) == frozenset()


def test_off_the_hand_back_changes_nothing_and_on_the_rule_driver_keeps_a_slow_car_at_a_give_way_line():
    def drive(hand_back, states):
        env, driver = _Env(), _Driver()
        env.graph = _Graph()
        hook = L.Hook(driver, lambda agent: _observation(), network=_network(-2.), hand_back=hand_back)
        driver._last_request = {}
        out = []
        for k, state in enumerate(states):
            env.time = .1 * k
            env.states = {'agent_1': state}
            out.append(driver.decide(env, 'agent_1', 1.))
        return hook, driver, out

    slow, fast = dict(speed=2., lane_id='give_0'), dict(speed=10., lane_id='main_0')
    # off: the network drives every decision; no new count, row or array
    hook, driver, out = drive(None, [slow, fast])
    assert [a[0] for a in out] == pytest.approx([-2., -2.]) and hook.count == dict(decisions=2, network=2, lane_differs=0)
    assert 'handed' not in hook.rows and 'handed' not in out[0][2]['learned']
    # on, slow on the give-way lane: the rule driver's request and lane, its memory left alone
    hook, driver, out = drive('giveway-v1', [slow])
    assert out[0][0] == 1. and out[0][2]['learned']['handed'] and out[0][2]['learned']['network_request'] == -2.
    assert hook.count == dict(decisions=1, network=0, lane_differs=0, handed=1) and driver._last_request == {}
    assert hook.rows['driven'] == [False] and hook.rows['handed'] == [True] and hook.rows['applied'] == [1.]
    assert hook.rows['asked'] == pytest.approx([-2.]) and hook.handed[0][1:3] == ('agent_1', 'give_0')
    # held until it is both fast and off the zone: the junction lane, then slow on the main lane, then fast there
    states = [slow, dict(speed=6., lane_id=':j_0_0'), dict(speed=4., lane_id='main_0'), fast, fast]
    hook, driver, out = drive('giveway-v1', states)
    assert [a[0] for a in out] == pytest.approx([1., 1., 1., -2., -2.])
    assert hook.count == dict(decisions=5, network=2, lane_differs=0, handed=3)
    # not taken: at 3 m/s or more on the give-way lane, or slow on a zipper, a guarded or a lone entry
    for state in (dict(speed=3., lane_id='give_0'), dict(speed=1., lane_id='zip_0'), dict(speed=1., lane_id='held_0'),
                  dict(speed=1., lane_id=':h_0_0'), dict(speed=1., lane_id='lone_0'), dict(speed=1., lane_id='main_0')):
        hook, driver, out = drive('giveway-v1', [state])
        assert out[0][0] == pytest.approx(-2.) and hook.count['handed'] == 0, state
    # a car put back on the road (a gap in its decisions) is no longer held
    hook, driver, out = drive('giveway-v1', [slow])
    hook.forget('agent_1')
    assert not hook._held
