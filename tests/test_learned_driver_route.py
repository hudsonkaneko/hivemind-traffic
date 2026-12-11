"""The learned driver's route inputs, the widened network and the fit that goes on from it: no SUMO here."""
from pathlib import Path

import numpy as np
import pytest

from traffic import learned_driver as L

ROOT = Path(__file__).resolve().parents[1]
D10 = ROOT / 'policies/learned-driver/d10-wide/policy.npz'


def _random_network(inputs='scene14', hidden=16, seed=0):
    """A small two-stage network of the shape `fit(..., wanted=True, ceiling=True, aux>0)` gives."""
    rng = np.random.default_rng(seed)
    size = L.input_size(inputs)
    layer = lambda a, b: (rng.normal(0., .2, (a, b)).astype(np.float32), rng.normal(0., .1, b).astype(np.float32))
    first = [layer(size, hidden), layer(hidden, 1 + len(L.TERM_COLUMNS))]
    main = [layer(size + 3, hidden), layer(hidden, 4)]
    meta = dict(inputs=inputs, target='change', mean=rng.normal(0., .1, size).tolist(),
                std=(1. + rng.random(size)).tolist(), stage_ceiling=True, aux=.5)
    return L.Network(main, meta, first)


def _samples(path, n=600, seed=0, route=True):
    """Samples as a run with `--scene` keeps them: open road, no other car, and (with `route`) a route that asks
    half of the cars to move one lane left, which the teacher then does."""
    rng = np.random.default_rng(seed)
    x = rng.normal(0., .3, (n, L.OBSERVATION)).astype(np.float32)
    x[:, list(L.ALLOWED)] = 1.
    scene = np.empty((n, L.SCENE_SIZE), np.float16)
    scene[:, :L.SCENE_BANDS] = np.tile((0., 1.), L.SCENE_BANDS // 2)
    scene[:, L.SCENE_BANDS:] = np.tile(L.NO_CAR, L.SCENE['way'] + L.SCENE['merging'])
    move = rng.random(n) < .5
    data = dict(x=x, request=(L.SCALE * x[:, L.OWN_ACCELERATION]).astype(np.float32),
                lane=np.where(move & route, 1, 0).astype(np.int8), term=np.zeros(n, np.int8),
                car=np.arange(n, dtype=np.int16), t=np.zeros(n, np.float32), speed=np.full(n, 20., np.float32),
                give_way=np.zeros(n, bool), term_names=np.asarray(L.TERMS), wanted=np.zeros(n, np.float32),
                terms=np.full((n, len(L.TERM_COLUMNS)), np.nan, np.float32), scene=scene,
                extra=np.zeros((n, L.EXTRA_SIZE), np.float16), curves=np.zeros((n, L.CURVE_SIZE), np.float32),
                own=np.zeros((n, L.OWN_SIZE), np.float32), conflict=np.zeros(n, np.float32))
    if route:
        data['route'] = np.where(move[:, None], (1., 120.), L.NO_ROUTE).astype(np.float32)
    np.savez(path, **data)
    return move


def test_the_route_inputs_read_no_route_as_zeros():
    assert L.route_part(L.NO_ROUTE).tolist() == [0., 0.]
    assert L.route_part((2., 750.)).tolist() == [1., .5]
    assert L.route_part((-9., 0.)).tolist() == [-2., 1.]
    assert L.route_part((1., 5000.)).tolist() == [.5, 0.]
    assert L.route_part((float('nan'), float('nan'))).tolist() == [0., 0.]
    assert L.input_size('scene14-route') == L.input_size('scene14') + L.ROUTE_SIZE == 637


def test_a_widened_network_answers_as_before_whatever_the_route_says():
    network = _random_network()
    wide = L.widen(network)
    rng = np.random.default_rng(1)
    x = rng.normal(0., 1., (50, L.input_size('scene14'))).astype(np.float32)
    observations = rng.normal(0., .3, (50, L.OBSERVATION)).astype(np.float32)
    before = network.requests(x, observations)
    for route in (np.zeros((50, 2)), rng.normal(0., 3., (50, 2))):
        after = wide.requests(np.concatenate([x, route.astype(np.float32)], axis=1), observations)
        assert np.allclose(before[0], after[0], atol=1e-5) and np.allclose(before[1], after[1], atol=1e-5)
    assert wide.inputs == 'scene14-route' and wide.meta['widened_from'] == 'scene14'
    with pytest.raises(ValueError):
        L.widen(wide)
    with pytest.raises(ValueError):
        L.widen(network, 'scene13')


@pytest.mark.skipif(not D10.exists(), reason='the d10-wide network is not in this checkout')
def test_d10_wide_widened_answers_as_d10_wide(tmp_path):
    network = L.Network.load(D10)
    L.widen(network).save(tmp_path / 'wide.npz')
    wide = L.Network.load(tmp_path / 'wide.npz')
    rng = np.random.default_rng(2)
    x = (network.mean + network.std * rng.normal(0., 1., (200, len(network.mean)))).astype(np.float32)
    observations = rng.normal(0., .3, (200, L.OBSERVATION)).astype(np.float32)
    route = rng.normal(0., 2., (200, 2)).astype(np.float32)
    before, after = network.requests(x, observations), wide.requests(np.concatenate([x, route], axis=1), observations)
    assert np.allclose(before[0], after[0], atol=1e-4) and np.allclose(before[1], after[1], atol=1e-4)
    assert (np.argmax(before[1], axis=1) == np.argmax(after[1], axis=1)).all()


class _Env:
    def __init__(self):
        self.time, self.states = 0., {'agent_1': dict(speed=10., lane_id='a_0')}
        self.graph = type('G', (), dict(yield_entries=()))()


class _Driver:
    def decide(self, env, agent, ceiling):
        return 0., 0, dict(terms=dict(free=0.))


def test_the_hook_keeps_the_route_and_gives_it_to_the_network(tmp_path):
    size = L.input_size('scene14-route')
    weight = np.zeros((size, 4), np.float32)
    weight[size - 2, 3] = 10.                               # lanes to move left -> the score of 'left'
    network = L.Network([(weight, np.array([0., 0., 1., 0.], np.float32))],
                        dict(inputs='scene14-route', mean=[0.] * size, std=[1.] * size))
    observation = np.zeros(L.OBSERVATION, np.float32)
    observation[list(L.ALLOWED)] = 1.
    routes = {'agent_1': (1., 80.)}
    env, driver = _Env(), _Driver()
    hook = L.Hook(driver, lambda agent: observation, network=network, route_of=lambda e, a: routes.get(a))
    assert driver.decide(env, 'agent_1', 1.)[1] == 1         # the route asks for a move left and the network makes it
    routes.clear()
    env.time = .1
    assert driver.decide(env, 'agent_1', 1.)[1] == 0         # no route: it keeps its lane
    hook.save(tmp_path / 'samples.npz')
    kept = np.load(tmp_path / 'samples.npz')['route']
    assert kept[0].tolist() == [1., 80.] and kept[1, 0] == 0. and np.isinf(kept[1, 1])
    # without `route_of` nothing is kept and the same network reads 'no route'
    plain = L.Hook(_Driver(), lambda agent: observation, network=network)
    assert 'route' not in plain.rows and plain.driver.decide(env, 'agent_1', 1.)[1] == 0


def test_samples_without_a_route_are_fitted_as_no_route(tmp_path):
    _samples(tmp_path / 'old.npz', n=40, route=False)
    rows = L.windows(L.load(tmp_path / 'old.npz'), 'scene14-route')
    assert rows.shape == (40, 637) and not rows[:, -2:].any()
    assert not L.before_split(L.load(tmp_path / 'old.npz')).any()


def test_the_split_weight_and_thinning(tmp_path):
    move = _samples(tmp_path / 'new.npz', n=400)
    data = L.load(tmp_path / 'new.npz')
    assert (L.before_split(data) == move).all()
    assert not L.before_split(data, within_m=100.)[~move].any()
    plain, _ = L.weights(data, event=5.)
    heavy, _ = L.weights(data, event=5., split=4.)
    assert np.allclose(heavy[move], 4. * plain[move]) and np.allclose(heavy[~move], plain[~move])
    whole = L.fit([tmp_path / 'new.npz'], None, inputs='scene14-route', hidden=(8,), epochs=1, batch=64,
                  log=lambda text: None)
    thinned = L.fit([tmp_path / 'new.npz'], None, inputs='scene14-route', hidden=(8,), epochs=1, batch=64, thin=4,
                    log=lambda text: None)
    # a lane move is a merge moment, so every such row stays; one in four of the others
    others = int((~move).sum())
    assert whole.meta['samples'] == 400
    assert thinned.meta['samples'] == int(move.sum()) + len(range(0, 400, 4)) - int(move[::4].sum())
    assert thinned.meta['samples'] < int(move.sum()) + others and thinned.meta['thin'] == 4


def test_a_fit_goes_on_from_a_widened_network_and_learns_the_route(tmp_path):
    _samples(tmp_path / 'old.npz', route=False)
    move = _samples(tmp_path / 'new.npz', seed=3)
    base = L.fit([tmp_path / 'old.npz'], None, inputs='scene14', hidden=(32,), epochs=10, batch=64, wanted=True,
                 ceiling=True, aux=.5, log=lambda text: None)
    wide = L.widen(base)
    wide.save(tmp_path / 'wide.npz')
    data = L.load(tmp_path / 'new.npz')
    rows = L.windows(data, 'scene14-route')
    lanes = lambda network: np.argmax(network.requests(rows, data['x'])[1], axis=1) - 1
    assert not lanes(wide).any()                             # the network that never saw a route keeps its lane
    tuned = L.fit([tmp_path / 'new.npz', tmp_path / 'old.npz'], tmp_path / 'tuned.npz', inputs='scene14-route',
                  epochs=30, batch=64, rate=3e-3, split=3., init=tmp_path / 'wide.npz', log=lambda text: None)
    assert np.array_equal(tuned.mean, wide.mean) and np.array_equal(tuned.std, wide.std)
    assert [w.shape for w, _ in tuned.layers] == [w.shape for w, _ in wide.layers] and tuned.first is not None
    assert tuned.meta['fine_tuned'] and tuned.meta['started_from'].endswith('wide.npz')
    assert (lanes(tuned) == data['lane']).mean() > .95 and lanes(tuned)[move].mean() > .9
    with pytest.raises(ValueError):
        L.fit([tmp_path / 'new.npz'], None, inputs='scene14-route', init=base, log=lambda text: None)
    # no step taken: the same answers as the network it started from
    still = L.fit([tmp_path / 'new.npz'], None, inputs='scene14-route', epochs=0, init=wide, log=lambda text: None)
    assert np.allclose(still.requests(rows, data['x'])[0], wide.requests(rows, data['x'])[0], atol=1e-5)
