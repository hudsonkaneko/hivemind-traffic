"""The policy-share setting on the LA scene (experiments/live_traffic_server.py `share`, traffic/la_live.py).

The Adams section keeps the same number of cars whatever share the policy drives; the policy has at most 24 cars.
Needs libsumo, the LA model and the LA corridor networks (outputs/highway-flow-rl/v12/la-corridors-exact-01, kept
out of Git); skipped without them.
"""
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
CORRIDOR = ROOT / 'outputs/highway-flow-rl/v12/la-corridors-exact-01/la-110-sb-adams-onramp/network.net.xml'
pytestmark = pytest.mark.skipif(not CORRIDOR.exists(), reason='the LA corridor networks are not in this checkout')


def test_share_keeps_the_section_and_caps_at_24(tmp_path):
    pytest.importorskip('libsumo')
    from experiments.live_traffic_server import Server
    from traffic.la_live import LaPolicyLoop
    out = ROOT / 'outputs/live-loop/tests'
    out.mkdir(parents=True, exist_ok=True)
    scene = LaPolicyLoop(out / tmp_path.name, total=1200, ours=0, seed=4)
    try:
        section = scene.corridor_cars(1200)
        assert scene.health['corridor_cars'] == section and section == round(1200 * scene.share)
        server = SimpleNamespace(loop=scene)
        apply = Server._apply.__get__(server)
        apply(dict(cmd='share', value=25))
        assert scene.health['ours'] == round(.25 * section) and scene.health['corridor_cars'] == section
        for _ in range(30):
            scene.step()
        assert scene.frame()['ours_on_road'] == round(.25 * section)
        event = apply(dict(cmd='share', value=100))
        assert scene.health['ours'] == min(24, section) and scene.health['corridor_cars'] == section
        assert section <= 24 or 'note' in event
        apply(dict(cmd='share', value=0))
        assert scene.health['ours'] == 0 and scene.health['corridor_cars'] == section
    finally:
        scene.close()
