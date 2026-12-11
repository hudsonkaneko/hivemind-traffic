"""The LA loop scene's speed-only pieces (traffic/la_sandbox_fast.py) give what the code they stand in for gives.

No SUMO for the first tests: the array message delivery against a straight copy of the environment's own loop on
made-up positions (pairs at exactly 150.0 m, packet loss above zero, inboxes that already hold messages), the one
query for the cars near every policy car against `_States.near`, the option's names. The last test is a short SUMO
run of a small scene with the pieces off and on (skipped without libsumo and the LA files).
"""
import json
import math
import os
import random
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
LANEGRAPH = ROOT / 'highway_usd/la_10_110/lanegraph.json'
CORRIDOR = ROOT / 'outputs/highway-flow-rl/v12/la-corridors-exact-01/la-110-sb-adams-onramp/network.net.xml'


def original_delivery(agents, snapshots, before, states, inbox, stats, rng, packet_loss):
    """environments/highway_environment_v05.py, `step`, the lines after `self._advance()`: a straight copy, with
    `self.` taken off the names (and the test for a channel that is off left out: it is on)."""
    for receiver in agents:
        if receiver not in states:
            continue
        for sender, message in snapshots.items():
            if sender == receiver:
                continue
            if math.hypot(message['x'] - before[receiver]['x'], message['y'] - before[receiver]['y']) > 150:
                continue
            if rng.random() < packet_loss:
                stats['dropped_messages'] += 1
                continue
            inbox[receiver][sender] = message
            stats['delivered_messages'] += 1
            stats['delivered_bytes'] += len(json.dumps(message, sort_keys=True, separators=(',', ':')).encode())


def _scene(seed, cars, spread):
    """Made-up policy cars: a cloud, and cars set at exactly 150 m, a hair inside and a hair outside of others."""
    rng = random.Random(seed)
    places = [(rng.uniform(-spread, spread), rng.uniform(-spread, spread)) for _ in range(cars)]
    x, y = places[0]
    places += [(x + 150., y), (x, y - 150.), (x + 90., y + 120.), (x - 120., y - 90.),          # exactly 150.0
               (math.nextafter(x + 150., math.inf), y), (math.nextafter(x + 150., -math.inf), y),
               (x + 150.0000001, y + 1e-9), (x + 149.9999999, y), (x, y), (x + 149.99, y + 1.)]
    places += [(0., 0.), (150., 0.), (0., 150.), (90., 120.), (-90., -120.), (150., 1e-7), (106.06601717798213,
               106.06601717798213)]
    names = [f'agent_{k}' for k in range(len(places))]
    rng.shuffle(names)                                       # the order of the cars is not the order of their names
    return {name: dict(id=name, x=float(px), y=float(py), speed=rng.uniform(0., 30.),
                       acceleration=rng.uniform(-3., 2.)) for name, (px, py) in zip(names, places)}


def _step(before, agents, time, rng):
    return {a: dict(time=time, x=before[a]['x'], y=before[a]['y'], speed=before[a]['speed'],
                    acceleration=before[a]['acceleration'], requires_merge=float(rng.random() < .3),
                    request=rng.uniform(-4.5, 2.), lane_intent=rng.choice((-1, 0, 1))) for a in agents}


def _both(seed, cars, spread, packet_loss, steps=3, generator=np.random.default_rng):
    from traffic import la_sandbox_fast as F
    made = random.Random(seed + 1)
    outcomes = []
    for deliver in (original_delivery, F.deliver):
        local = random.Random(seed + 2)
        before = _scene(seed, cars, spread)
        agents = list(before)
        # an inbox is never emptied: some already hold messages, in an order of their own
        inbox = {a: {} for a in agents}
        for a in agents[::3]:
            for other in local.sample(agents, 5):
                inbox[a][other] = dict(time=-1., x=0., y=0., speed=0., acceleration=0., requires_merge=0.,
                                       request=0., lane_intent=0)
        stats = dict(dropped_messages=0, delivered_messages=0, delivered_bytes=0)
        rng = generator(seed)
        pairs = 0
        for step in range(steps):
            gone = set(local.sample(agents, 4))              # a car that left during the step receives nothing
            states = {a: before[a] for a in agents if a not in gone}
            snapshots = _step(before, agents, .1 * step, local)
            result = deliver(agents, snapshots, before, states, inbox, stats, rng, packet_loss)
            assert result is None or result >= 0
            pairs += (len(agents) - len(gone)) * (len(agents) - 1)
            # the cars move on a little, so the pairs near the line change from step to step
            before = {a: dict(s, x=s['x'] + local.uniform(-2., 2.), y=s['y'] + local.uniform(-2., 2.))
                      for a, s in before.items()}
        state = rng.bit_generator.state if hasattr(rng, 'bit_generator') else rng.getstate()
        outcomes.append(dict(inbox=[(a, [(s, id_free(m)) for s, m in box.items()]) for a, box in inbox.items()],
                             stats=stats, state=state, pairs=pairs))
    assert made.random() >= 0.
    return outcomes


def id_free(message):
    return tuple(sorted(message.items()))


@pytest.mark.parametrize('packet_loss', (0., .25, 1.))
def test_the_array_delivery_is_the_original_loop_pair_for_pair(packet_loss):
    """Several thousand pairs a step: the same messages in the same inboxes in the same order, the same counters,
    and the generator left in the same state (so the same number of draws in the same order)."""
    first, second = _both(seed=11, cars=90, spread=400., packet_loss=packet_loss)
    assert first['pairs'] > 25000                            # pairs tested, over the three steps
    assert first['stats'] == second['stats']
    assert first['state'] == second['state']
    assert first['inbox'] == second['inbox']                 # contents and the order of each inbox's keys
    total = first['stats']['delivered_messages'] + first['stats']['dropped_messages']
    assert total > 3000
    if packet_loss == 0.:
        assert first['stats']['dropped_messages'] == 0 and first['stats']['delivered_bytes'] > 100 * total
    elif packet_loss == 1.:
        assert first['stats']['delivered_messages'] == 0
    else:
        assert .15 * total < first['stats']['dropped_messages'] < .35 * total


def test_pairs_on_the_150_m_line_are_decided_as_the_original_decides_them():
    from traffic import la_sandbox_fast as F
    points = dict(a=(0., 0.), on=(150., 0.), on2=(90., 120.), over=(math.nextafter(150., math.inf), 0.),
                  under=(math.nextafter(150., -math.inf), 0.), far=(150.0002, 0.), close=(149.9998, 0.))
    before = {name: dict(x=x, y=y) for name, (x, y) in points.items()}
    agents = list(before)
    snapshots = {a: dict(time=0., x=before[a]['x'], y=before[a]['y'], request=0.) for a in agents}
    boxes = []
    for deliver in (original_delivery, F.deliver):
        inbox = {a: {} for a in agents}
        stats = dict(dropped_messages=0, delivered_messages=0, delivered_bytes=0)
        deliver(agents, snapshots, before, before, inbox, stats, np.random.default_rng(3), 0.)
        boxes.append(({a: list(box) for a, box in inbox.items()}, stats))
    assert boxes[0] == boxes[1]
    heard = boxes[1][0]['a']
    assert {'on', 'on2', 'under', 'close'} <= set(heard)     # exactly 150.0 m is in range: only "> 150" is out
    assert 'far' not in heard
    assert ('over' in heard) == (math.hypot(points['over'][0], 0.) <= 150)
    # the messages put in the inboxes are the senders' own objects, one for every receiver
    inbox = {a: {} for a in agents}
    F.deliver(agents, snapshots, before, before, inbox,
              dict(dropped_messages=0, delivered_messages=0, delivered_bytes=0), np.random.default_rng(3), 0.)
    assert all(message is snapshots[sender] for box in inbox.values() for sender, message in box.items())


def test_a_batch_of_draws_is_the_single_draws_for_the_environments_generator():
    """The environment's generator is numpy's `default_rng(seed)` (environments/i110_merge_env.py). The array
    delivery draws a receiver block's pairs in one call; that must be the same numbers as one call for each, and
    leave the generator where the single draws leave it. A call for no draws must draw nothing."""
    single, batch = np.random.default_rng(873), np.random.default_rng(873)
    assert type(single) is np.random.Generator
    sizes = [0, 1, 7, 0, 4096, 3, 1000, 1, 0, 255]
    ones = [single.random() for _ in range(sum(sizes))]
    many = np.concatenate([batch.random(size) for size in sizes])
    assert many.dtype == np.float64 and many.tolist() == ones
    assert single.bit_generator.state == batch.bit_generator.state
    assert single.random() == batch.random()


def test_another_generator_is_drawn_from_one_draw_at_a_time():
    """Anything that is not numpy's own generator (a wrapper put round it, Python's `random`) gets single draws."""
    first, second = _both(seed=5, cars=40, spread=250., packet_loss=.4, generator=random.Random)
    assert first['stats'] == second['stats'] and first['state'] == second['state']
    assert first['inbox'] == second['inbox'] and first['stats']['dropped_messages'] > 100


def test_positions_that_are_not_plain_floats_are_left_to_the_original_loop():
    from traffic import la_sandbox_fast as F
    for odd in (np.float32(3.), 3, float('nan'), float('inf')):
        before = dict(a=dict(x=0., y=0.), b=dict(x=odd, y=1.))
        snapshots = {a: dict(time=0., x=s['x'], y=s['y']) for a, s in before.items()}
        inbox, stats, rng = dict(a={}, b={}), dict(delivered_messages=0), np.random.default_rng(1)
        state = rng.bit_generator.state
        assert F.deliver(list(before), snapshots, before, before, inbox, stats, rng, 0.) is None
        assert inbox == dict(a={}, b={}) and stats == dict(delivered_messages=0)
        assert rng.bit_generator.state == state              # nothing drawn


def _cars(seed, count, spread):
    rng = random.Random(seed)
    cars = {}
    for k in range(count):
        name = f'agent_{k}' if k % 3 == 0 else f'sumo_{k}'
        cars[name] = dict(id=name, x=rng.uniform(-spread, spread), y=rng.uniform(-spread, spread), lane_id='a_0',
                          lane_position=0.)
    x, y = cars['agent_0']['x'], cars['agent_0']['y']
    for k, (dx, dy) in enumerate(((600., 0.), (0., -600.), (360., 480.), (-480., -360.),
                                  (math.nextafter(600., math.inf), 0.), (math.nextafter(600., -math.inf), 0.),
                                  (600.0000001, 0.), (599.9999999, 0.), (0., 0.), (424.26406871192853,
                                  424.26406871192853))):
        cars[f'edge_{k}'] = dict(id=f'edge_{k}', x=x + dx, y=y + dy, lane_id='a_0', lane_position=0.)
    names = list(cars)
    rng.shuffle(names)                                       # the states' order is SUMO's, not the names'
    return {name: cars[name] for name in names}


@pytest.mark.skipif(not LANEGRAPH.exists(), reason='the LA model is not in this checkout')
def test_one_query_gives_every_policy_car_the_view_that_near_builds_for_it():
    from traffic import la_sandbox as M, la_sandbox_fast as F
    for seed, count, spread in ((1, 700, 1500.), (2, 300, 500.), (3, 40, 5000.)):
        cars = _cars(seed, count, spread)
        plain, fast = M._States(cars), M._States(cars)
        fast.__class__ = F.FastStates                        # as the fast environment does after a step
        policy = [name for name in cars if name.startswith('agent_')]
        fast._fast_names = policy + ['not_a_car']
        assert fast._fast_made is None
        for name in list(cars):                              # policy cars from the one query, the others as before
            a, b = plain.near(name, M.FOCUS_M), fast.near(name, M.FOCUS_M)
            assert type(b) is M._View and b.parent is fast and b._occupancy is None
            assert list(a) == list(b), name                  # the same cars in the same order
            assert all(state is dict.__getitem__(fast, other) for other, state in dict.items(b))
            assert fast.near(name, M.FOCUS_M) is b           # built once
            assert b['agent_0'] is fast['agent_0'] and 'agent_0' in b
        assert fast._fast_made == len(policy)                # one query, for the policy cars
        on_the_line = [n for n in plain.near('agent_0', M.FOCUS_M) if n.startswith('edge_')]
        assert {'edge_0', 'edge_1', 'edge_2', 'edge_3', 'edge_5', 'edge_7', 'edge_8'} <= set(on_the_line)
        assert 'edge_6' not in on_the_line
        for name in policy[:20]:                             # another radius is built by the original code
            assert list(plain.near(name, M.CONTEXT_M)) == list(fast.near(name, M.CONTEXT_M))
            assert list(plain.near(name, 1e9)) == list(fast.near(name, 1e9)) == list(cars)


@pytest.mark.skipif(not LANEGRAPH.exists(), reason='the LA model is not in this checkout')
def test_a_view_a_car_already_has_is_kept_and_odd_positions_go_to_the_original_code():
    from traffic import la_sandbox as M, la_sandbox_fast as F
    cars = _cars(4, 60, 900.)
    states = M._States(cars)
    kept = states.near('agent_0', M.FOCUS_M)
    assert F.fill_views(states, ['agent_0', 'agent_3', 'agent_3'], M.FOCUS_M) == 1
    assert states.near('agent_0', M.FOCUS_M) is kept
    odd = M._States(dict(cars, agent_0=dict(cars['agent_0'], x=np.float32(1.))))
    assert F.fill_views(odd, ['agent_3'], M.FOCUS_M) is None and not odd._views
    odd.__class__ = F.FastStates
    odd._fast_names = ['agent_3']
    plain = M._States(dict(cars, agent_0=dict(cars['agent_0'], x=np.float32(1.))))
    assert list(odd.near('agent_3', M.FOCUS_M)) == list(plain.near('agent_3', M.FOCUS_M))


@pytest.mark.skipif(not LANEGRAPH.exists(), reason='the LA model is not in this checkout')
def test_the_option_names_its_pieces_and_off_is_the_scene_itself():
    from traffic import la_sandbox as M, la_sandbox_fast as F
    assert F.parse(None) == F.parse('') == F.parse(' , ') == ()
    assert F.parse('exact') == F.EXACT == ('messages', 'merge-distance', 'own-set', 'near')
    assert 'no-log' not in F.parse('exact')                  # it changes a file a run writes
    assert F.parse('near, messages') == ('messages', 'near') == F.parse(['near', 'messages'])
    assert F.parse('exact,no-log') == F.PIECES and F.parse('no-log') == ('no-log',)
    for wrong in ('fast', 'exact,logs', 'Messages', 'all'):
        with pytest.raises(ValueError):
            F.parse(wrong)
    assert F.scene(None) is M.Sandbox and F.scene('') is M.Sandbox
    scene = F.scene('messages,near')
    assert issubclass(scene, F.FastSandbox) and issubclass(scene, M.Sandbox) and scene.fast == ('messages', 'near')
    assert issubclass(scene.env_class, M.SandboxEnv) and scene.env_class.fast == {'messages', 'near'}
    assert F.FastEnv.fast == frozenset() and F.FastSandbox.fast == ()


@pytest.mark.skipif(not LANEGRAPH.exists(), reason='the LA model is not in this checkout')
def test_the_runner_takes_the_option_and_refuses_a_name_it_does_not_know(tmp_path, monkeypatch):
    from experiments import learned_driver_run as R
    from traffic import la_sandbox as M
    monkeypatch.setattr(R, 'low_priority', lambda: None)
    seen = {}
    monkeypatch.setattr(R, 'loop', lambda args: seen.update(fast=args.fast, state=args.state))
    R.main(['loop', '--seed', '1', '--name', 'x'])
    assert seen == dict(fast=None, state=False)              # off unless asked for
    R.main(['loop', '--seed', '1', '--name', 'x', '--fast', 'exact', '--state'])
    assert seen == dict(fast='exact', state=True)
    with pytest.raises(SystemExit):                          # the ramp scenes have no such option
        R.main(['ramp', '--seed', '1', '--name', 'x', '--fast', 'exact'])
    monkeypatch.undo()
    monkeypatch.setattr(R, 'OUT', tmp_path)
    monkeypatch.setattr(R, 'low_priority', lambda: None)
    before = M.Sandbox
    with pytest.raises(ValueError):                          # before any folder is made or scene built
        R.main(['loop', '--seed', '1', '--name', 'x', '--fast', 'quick'])
    assert not list(tmp_path.iterdir()) and M.Sandbox is before


def test_the_environment_builder_stand_in_swaps_only_the_loop_scenes_class():
    pytest.importorskip('traffic.la_sandbox')
    from traffic import la_sandbox as M, la_sandbox_fast as F

    class Base:
        other = 'kept'

        def env_for(self, cfg, row, directory, env_class=None, **extra):
            return env_class, extra

    stand_in = F._EnvFor(Base(), F.FastEnv)
    assert stand_in.env_for(1, 2, 3, env_class=M.SandboxEnv, drive_limit=4) == (F.FastEnv, dict(drive_limit=4))
    assert stand_in.env_for(1, 2, 3, env_class=dict)[0] is dict and stand_in.env_for(1, 2, 3)[0] is None
    assert stand_in.other == 'kept'


def test_the_same_tool_names_the_first_row_that_differs():
    from experiments import learned_driver_same as S
    row = dict(t=.3, car='agent_7', lane='a_0', speed_m_s=12.5, requested_m_s2=.4, override_causes=[])
    a = [json.dumps(dict(row, t=t)) for t in (.1, .2, .3)]
    b = list(a)
    assert S.first_row_difference(a, b) is None
    b[2] = json.dumps(dict(row, requested_m_s2=.5))
    assert S.first_row_difference(a, b) == (2, .3, 'agent_7', 'requested_m_s2', .4, .5)
    assert S.difference(dict(a=float('nan'), b=[1, 2]), dict(a=float('nan'), b=[1, 2])) is None
    assert S.difference(dict(a=1, b=[1, 2]), dict(a=1, b=[1, 3])) == ('/b/1', 2, 3)
    assert S.difference(dict(a=1), dict(a=1.)) == ('/a', 1, 1.)
    assert S.strip(dict(step_ms=1, wall_s=2, fast=dict(pieces=['near']), marks=[dict(env_ms=3, cars=4)])) == \
        dict(marks=[dict(cars=4)])


@pytest.mark.skipif(os.name != 'nt', reason='Windows priority classes')
def test_a_run_puts_its_own_process_at_below_normal_priority():
    """The runner's `low_priority` used to hand Windows a cut handle, and the run stayed at normal priority while
    its helper processes were below normal. In a process of its own, so the tests' priority is left alone."""
    code = ("import ctypes, sys; sys.path.insert(0, '.'); k = ctypes.windll.kernel32; "
            "k.GetCurrentProcess.restype = ctypes.c_void_p; k.GetPriorityClass.argtypes = [ctypes.c_void_p]; "
            "from experiments import learned_driver_run as R; R.low_priority(); "
            "print(k.GetPriorityClass(k.GetCurrentProcess()))")
    done = subprocess.run([sys.executable, '-c', code], cwd=ROOT, capture_output=True, text=True, timeout=120)
    assert done.stdout.split() == [str(0x4000)], done.stderr           # BELOW_NORMAL_PRIORITY_CLASS


def _drive(directory, steps, pieces):
    """A short run of a small loop scene with these pieces on: what every car did, and what no file would hold."""
    from traffic import la_sandbox as M, la_sandbox_fast as F
    keep = M.WORKERS_FROM
    M.WORKERS_FROM = 1                                       # the helper processes too, as on the full scene
    try:
        scene = F.scene(pieces)(directory, total=90, ours=40, seed=2, workers=2)
        env = scene.env
        assert (type(env).__mro__[1] is F.FastEnv) == bool(pieces) and isinstance(env, M.SandboxEnv)
        assert set(getattr(env, 'fast', ())) == set(pieces)
        rows = []
        try:
            for _ in range(steps):
                scene.step()
                rows.append(({name: (s['lane_id'], s['lane_position'], s['speed'], s['x'], s['y'])
                              for name, s in env.states.items()},
                             {a: (i.get('requested_acceleration'), i.get('applied_acceleration'), i.get('lane_request'),
                                  bool(i.get('override')), tuple(i.get('override_causes') or ()))
                              for a, i in scene.last_infos.items()},
                             {a: o.tolist() for a, o in scene.obs.items()}))
            out = dict(rows=rows, stats={k: env.stats.get(k) for k in ('delivered_messages', 'delivered_bytes',
                                                                       'dropped_messages')},
                       generator=env.rng.bit_generator.state, channel=env.communication,
                       inbox=[(a, [(s, tuple(sorted(m.items()))) for s, m in box.items()])
                              for a, box in env.inbox.items()],
                       used=F.used(scene) if pieces else None, log=type(scene.carlog).__name__,
                       logged=scene.carlog.count['car_steps'])
        finally:
            scene.close()
        return out
    finally:
        M.WORKERS_FROM = keep


@pytest.mark.skipif(not (LANEGRAPH.exists() and CORRIDOR.exists()), reason='the LA files are not in this checkout')
def test_a_short_run_with_every_exact_piece_on_is_the_run_with_them_off():
    """SUMO, a small scene (90 cars, 40 of them the policy's, the rule driver): every car's place and speed, every
    policy car's request, guard result and next observation at every step, and at the end the message counters,
    the generator and every inbox in order."""
    pytest.importorskip('libsumo')
    from traffic import la_sandbox_fast as F
    out = ROOT / 'outputs/live-loop/tests'
    out.mkdir(parents=True, exist_ok=True)
    directory = Path(tempfile.mkdtemp(dir=out))
    try:
        steps = 60
        off = _drive(directory / 'off', steps, ())
        assert off['log'] == 'CarLog' and off['logged'] == 40 * steps and off['channel'] == 'local'
        assert off['stats']['delivered_messages'] > 0
        on = _drive(directory / 'exact', steps, F.EXACT)
        for step, (a, b) in enumerate(zip(off['rows'], on['rows'])):
            assert a == b, f'step {step}'
        for key in ('stats', 'generator', 'inbox', 'channel', 'log', 'logged'):
            assert off[key] == on[key], key
        counts = on['used']['counts']
        assert on['used']['pieces'] == list(F.EXACT)
        assert counts['message_steps'] == steps and 'message_steps_left_to_the_loop' not in counts
        assert counts['messages'] == on['stats']['delivered_messages']
        assert counts['views'] >= 40 * (steps - 1) and counts['merge_distances_kept'] > 0 and counts['own_sets'] > 0
        quiet = _drive(directory / 'no-log', 5, ('no-log',))
        assert quiet['log'] == '_NoLog' and quiet['logged'] == 0 and quiet['rows'] == off['rows'][:5]
    finally:
        shutil.rmtree(directory, ignore_errors=True)
