"""traffic/fast_crossing.crossing_deficit gives bit-identical results to the original."""
import random
import struct
import sys
import timeit
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from traffic import fast_crossing as F                                # noqa: E402
from traffic import highway_flow_rl_v14_rewards as v14                # noqa: E402


def bits(x):
    return None if x is None else struct.pack('<d', x)


def cases(n, seed=0):
    rng = random.Random(seed)
    for _ in range(n):
        speed = rng.choice([0., rng.uniform(0, 35)])
        target = rng.choice([0., speed, rng.uniform(0, 35)])
        horizon = rng.choice([3., 6., 10.])
        distance = rng.choice([0., -1., rng.uniform(0, 300)])
        other = lambda: None if rng.random() < .25 else dict(x=rng.uniform(-80, 80), speed=rng.uniform(0, 35))
        yield speed, target, horizon, distance, other(), other()


def test_identical_bits_on_random_and_edge_inputs():
    original = F._ORIGINAL
    for args in cases(20000):
        a, b = original(*args), F.crossing_deficit(*args)
        assert bits(a[0]) == bits(b[0]) and bits(a[1]) == bits(b[1]), args


def test_install_swaps_the_module_function():
    saved = v14.crossing_deficit
    try:
        F.install()
        assert v14.crossing_deficit is F.crossing_deficit
    finally:
        v14.crossing_deficit = saved


if __name__ == '__main__':
    data = list(cases(2000, 1))
    for name, f in (('original', F._ORIGINAL), ('fast', F.crossing_deficit)):
        print(name, timeit.timeit(lambda: [f(*a) for a in data], number=5))
