"""traffic/fast_gap_plan.gap_plan (vectorization step 3) gives v14's gap plan bit for bit."""
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from traffic import fast_gap_plan as G                                # noqa: E402
from traffic import highway_flow_rl_v14_rewards as v14                # noqa: E402

ORIGINAL_CROSSING = v14.crossing_deficit


def _original():
    """v14's gap_plan as written, whatever this process has installed over it."""
    import importlib.util
    spec = importlib.util.spec_from_file_location('v14_pristine', v14.__file__)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.gap_plan


def cases(n, seed=0):
    rng = random.Random(seed)
    for k in range(n):
        speed = rng.choice([0., rng.uniform(0., 30.), rng.uniform(0., 3.)])
        allowed = rng.choice([rng.uniform(5., 30.), 26.8224, 0.])

        def neighbour():
            if rng.random() < .3:
                return None
            return dict(id=f'v{rng.randint(0, 9)}', bumper_gap_m=rng.choice([0., rng.uniform(0., 120.)]),
                        relative_speed_m_s=max(-speed, rng.uniform(-15., 15.)))
        entry = dict(entry_active=rng.random() < .9, known=rng.random() < .95, target_lane='t_0',
                     target_speed_limit=rng.uniform(8., 30.), front=neighbour(), rear=neighbour(),
                     distance_to_start_m=rng.choice([0., rng.uniform(0., 300.), rng.uniform(0., 20.), -1.]))
        context = dict(entry=entry, corridors=dict(own=dict(route=dict(
            reachable=rng.random() < .7, distance_m=rng.uniform(0., 500.)))))
        previous = None
        if rng.random() < .4:
            previous = dict(known=True, required=True, slot=rng.choice(['between', 'behind_rear', 'ahead_front']),
                            front_id=f'v{rng.randint(0, 9)}', rear_id=rng.choice([None, f'v{rng.randint(0, 9)}']))
        yield dict(speed=speed, allowed_speed=allowed), context, previous, rng.choice([.10, 0., .5])


def test_same_plan_bit_for_bit():
    original = _original()
    found = 0
    for state, context, previous, margin in cases(4000):
        a = original(state, context, previous_plan=previous, switch_margin=margin)
        b = G.gap_plan(state, context, previous_plan=previous, switch_margin=margin)
        assert repr(a) == repr(b), (state, context, previous, a, b)
        found += bool(a.get('crossing_time_s') is not None)
    assert found > 1000


def test_batch_is_crossing_deficit_bit_for_bit():
    rng = random.Random(4)
    rows, speed, line = [], 12., 40.
    for _ in range(500):
        other = lambda: None if rng.random() < .3 else dict(x=rng.uniform(-80, 80), speed=rng.uniform(0, 35))
        rows.append((rng.choice([0., speed, rng.uniform(0, 35)]), rng.choice([3., 6., 10.]), other(), other()))
    for speed, line in ((12., 40.), (0., 0.), (25., 300.), (3., 5.)):
        batch = G.crossing_batch(speed, line, rows, v14.SETTINGS)
        for row, got in zip(rows, batch):
            target, horizon, ahead, behind = row
            assert repr(got) == repr(ORIGINAL_CROSSING(speed, target, horizon, line, ahead, behind))
