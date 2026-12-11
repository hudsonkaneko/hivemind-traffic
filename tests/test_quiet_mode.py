"""traffic/quiet_mode.py: the same values as before, less work. Whole runs are compared in documentation/quiet-mode-v01.md."""
import copy
import random
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from traffic import quiet_mode as Q                                    # noqa: E402
from traffic.highway_v05_metrics import PostMergeTracker               # noqa: E402


def plain(rng, depth=0):
    kind = rng.randrange(8 if depth < 4 else 5)
    if kind == 0:
        return rng.uniform(-1e3, 1e3)
    if kind == 1:
        return rng.randrange(-5, 5)
    if kind == 2:
        return rng.choice([None, True, False, 'through', float('inf')])
    if kind == 3:
        return f's{rng.randrange(100)}'
    if kind == 4:
        return np.float64(rng.random())
    if kind == 5:
        return {f'k{i}': plain(rng, depth + 1) for i in range(rng.randrange(5))}
    if kind == 6:
        return [plain(rng, depth + 1) for _ in range(rng.randrange(5))]
    return tuple(plain(rng, depth + 1) for _ in range(rng.randrange(4)))


def same(a, b):
    assert type(a) is type(b)
    if isinstance(a, dict):
        assert list(a) == list(b)
        for k in a:
            same(a[k], b[k])
    elif isinstance(a, (list, tuple)):
        assert len(a) == len(b)
        for x, y in zip(a, b):
            same(x, y)
    else:
        assert a == b or (a != a and b != b)


def containers(x):
    if isinstance(x, dict):
        yield x
        for v in x.values():
            yield from containers(v)
    elif isinstance(x, list):
        yield x
        for v in x:
            yield from containers(v)
    elif isinstance(x, tuple):
        for v in x:
            yield from containers(v)


def test_plain_copy_equals_deepcopy_and_shares_no_container():
    rng = random.Random(0)
    for _ in range(500):
        value = {'target': plain(rng), 'rows': [plain(rng) for _ in range(3)], 'array': np.arange(3.)}
        fast, full = Q.plain_copy(value), copy.deepcopy(value)
        array = fast.pop('array')
        assert array is not value['array'] and (array == value['array']).all()
        full.pop('array')
        same(fast, full)
        originals = {id(c) for c in containers(value)}
        assert not originals & {id(c) for c in containers(fast)}


def test_tracker_state_unchanged_when_observe_is_quiet():
    def run(quiet):
        if quiet:
            Q.install_process()
        try:
            t = PostMergeTracker('car')
            t.mark_entry(0.)
            t.mark_merge_complete(0., 'through-0')
            returned = []
            for tick in range(120):
                returned.append(t.observe(tick / 10, speed_mps=10. + tick % 3, speed_limit_mps=12.,
                                          distance_m=float(tick), lane='through-0',
                                          collision=tick == 90, leader_headway_s=1. + tick / 100))
            return t.summary(), t.finish(arrived=True), returned, t.consume_stable_bonus()
        finally:
            Q.uninstall_process()
    loud, quiet = run(False), run(True)
    assert loud[0] == quiet[0] and loud[1] == quiet[1] and loud[3] == quiet[3]
    assert all(r is not None for r in loud[2]) and all(r is None for r in quiet[2])
    assert 'summary' not in vars(PostMergeTracker('x'))


def test_uninstall_restores_originals():
    import environments.highway_flow_rl_v14_env as v14
    before = (PostMergeTracker.observe, v14.deepcopy)
    Q.install_process()
    assert v14.deepcopy is Q.plain_copy
    Q.uninstall_process()
    assert (PostMergeTracker.observe, v14.deepcopy) == before


def test_null_carlog_and_layer_files_written_once(tmp_path):
    class Layer:
        def __init__(self):
            self.trace, self.writes = [], 0

        def write(self):
            self.writes += 1

    class Box:
        carlog, health = None, {}

    box, layer = Box(), Layer()
    try:
        Q.install(box, layer)
    finally:
        Q.uninstall_process()
    box.carlog.record(0., None, {}, ['agent_0'])
    assert box.carlog.count['car_steps'] == 0 and box.health['carlog'].startswith('off')
    layer.trace.append((1, 2))
    layer.write()
    assert layer.trace == [] and layer.writes == 0
    Q.finish(layer)
    assert layer.writes == 1


if __name__ == '__main__':
    sys.exit(pytest.main([__file__, '-q']))
