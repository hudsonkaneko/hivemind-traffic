"""The live scene of the hivemind stack on SUMO's own driver (traffic/live_sumo_hive.py) and the viewer's share
replay switch. The scene test needs libsumo and the LA model; the rest is pure Python."""
from pathlib import Path

import pytest

from scripts import live_isaac_viewer as V
from traffic import live_sumo_hive as L

ROOT = Path(__file__).resolve().parents[1]
LANEGRAPH = ROOT / 'highway_usd/la_10_110/lanegraph.json'


def test_hivemind_cars_are_nested_by_share():
    cars = [f'sumo_{i}' for i in range(200)]
    low, mid, high = (L.nested(cars, p, seed=3) for p in (20., 50., 80.))
    assert (len(low), len(mid), len(high)) == (40, 100, 160)
    assert set(low) <= set(mid) <= set(high)                        # raising the share keeps every hivemind car
    assert L.nested(cars, 50., seed=3) == mid                         # seeded
    assert L.nested(cars, 50., seed=4) != mid
    assert L.nested(cars, -5., 1) == [] and len(L.nested(cars, 150., 1)) == 200


def test_roles_mark_askers_and_helpers_among_hivemind_cars_only():
    class Layer:
        jobs = {'a': {}, 'x': {}}                                     # x is not a hivemind car: not drawn as one
        helping = {'b': 'a'}
    assert L.roles_of({'a', 'b', 'c'}, Layer()) == {'a': 2, 'b': 3, 'c': 1}
    assert L.roles_of({'a'}, None) == {'a': 1}


def test_replay_slider_picks_the_nearest_recorded_share():
    names = ['share_000', 'share_050', 'share_080', 'share_100']
    assert [V.nearest_variant(names, p) for p in (0, 24, 26, 64, 66, 91, 100)] == \
        ['share_000', 'share_000', 'share_050', 'share_050', 'share_080', 'share_100', 'share_100']
    assert V.nearest_variant([], 50) is None


@pytest.mark.skipif(not LANEGRAPH.exists(), reason='the LA model is not in this checkout')
def test_live_scene_changes_share_in_place():
    pytest.importorskip('libsumo')
    # the environment keeps its runs inside outputs/ (environments/i110_merge_env.py)
    scene = L.LiveSumoHive(ROOT / 'outputs/live-loop/tests/sumo-hive', total=150, share=50., seed=1)
    try:
        assert len(scene.hive) == 75 and scene.scene == 1
        for _ in range(100):
            scene.step()
        frame = scene.frame()
        roles = {c[0]: c[6] for c in frame['cars']}
        assert set(roles.values()) <= {0, 1, 2, 3}
        assert sum(r > 0 for r in roles.values()) == 75
        assert scene.legs.legs and set(scene.legs.legs) <= scene.hive
        before, legs_before = set(scene.hive), dict(scene.legs.legs)
        v = scene.env.conn.vehicle
        from traffic.driver_traits import AV
        car = sorted(before)[0]
        assert v.getTau(car) == pytest.approx(AV['tau'])                 # hivemind cars: the uniform AV type
        human = {c: v.getTau(c) for c in scene.env.states if c not in before}

        event = scene.command('share', 80)
        assert event['event'] == 'applied' and scene.scene == 1         # the same SUMO run
        assert len(scene.hive) == 120 and before <= scene.hive
        for car in before:                                              # a car that stays keeps its leg
            assert scene.legs.legs[car] is legs_before[car]
        for _ in range(600):
            scene.step()
        assert len(scene.pending) < 45                                  # taken on as they get room
        assert set(scene.legs.legs) <= scene.hive

        # quick moves while cars still wait for goals (Hudson's PC: 20 -> 100 -> 60 failed a step)
        scene.command('share', 100)
        waiting = set(scene.pending)
        scene.command('share', 60)
        assert waiting & scene.hive <= scene.pending | set(scene.legs.sequences)
        for _ in range(50):
            scene.step()
        assert set(scene.legs.hive) <= set(scene.legs.sequences)

        scene.command('share', 20)
        assert len(scene.hive) == 30 and scene.hive <= before         # nested: 20% is inside the old 50%
        for c, tau in human.items():                                    # cars let go: their own traits back
            if c not in scene.hive and c in scene.env.states:
                assert v.getTau(c) == pytest.approx(tau)
        assert set(scene.legs.legs) <= scene.hive and scene.legs.hive <= scene.hive
        for _ in range(50):
            scene.step()
        frame = scene.frame()
        assert sum(c[6] > 0 for c in frame['cars']) == 30
        assert frame['safety']['collisions'] == 0

        event = scene.command('total', 120)
        assert event['event'] == 'new scene' and scene.scene == 2 and len(scene.hive) == 24
    finally:
        scene.close()


def test_live_view_runs_the_latest_release_arm_by_default():
    """The live scene, its server and the viewer start with av-v7's layers (the sweep's arm without its AV type)."""
    import re
    from experiments import sumo_sweep
    root = Path(__file__).resolve().parents[1]
    av_type = 'traffic.driver_traits:UniformAV+'
    assert sumo_sweep.ARMS['av-v7'] == av_type + L.DEFAULT_BEHAVIOUR
    for script in ('experiments/live_traffic_server.py', 'scripts/live_isaac_viewer.py'):
        found = re.findall(r"add_argument\('--behaviour', default='([^']*)'", (root / script).read_text(encoding='utf-8'))
        assert found == [L.DEFAULT_BEHAVIOUR], script
