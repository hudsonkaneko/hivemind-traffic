"""Bottleneck flow (traffic/bottleneck_flow.py): a car counts once each time it gets past, after the warm-up."""
from traffic.bottleneck_flow import BottleneckFlow


class Edge:
    def __init__(self):
        self.cars, self.speed = {}, {}

    def getIDList(self):
        return ['past', 'before', 'other']

    def getLastStepVehicleIDs(self, edge):
        return tuple(self.cars.get(edge, ()))

    def getLastStepVehicleNumber(self, edge):
        return len(self.cars.get(edge, ()))

    def getLastStepMeanSpeed(self, edge):
        return self.speed.get(edge, 30.)


class Conn:
    def __init__(self):
        self.edge = Edge()


def test_counts_entries_after_warmup_by_kind_and_re_entry():
    conn = Conn()
    watch = dict(drop=dict(past='past', before='before'), gone=dict(past='not-in-this-network'))
    flow = BottleneckFlow(conn, {'h1', 'h2'}, measure_from_s=1., watch=watch)
    assert list(flow.watch) == ['drop']
    conn.edge.cars = {'past': ['h1'], 'before': ['r9']}
    conn.edge.speed = {'before': 1.}
    flow.tick(.5)                       # warm-up: h1 is seen, not counted
    flow.tick(1.0)                      # still on the road: not an entry
    conn.edge.cars['past'] = ['h1', 'r1']
    flow.tick(1.1)
    conn.edge.cars['past'] = ['r1']     # h1 leaves
    flow.tick(1.2)
    conn.edge.cars['past'] = ['r1', 'h1', 'h2']     # h1 comes round again: counted again
    flow.tick(1.3)
    for k in range(40):
        flow.tick(1.4 + .1 * k)
    s = flow.summary()['drop']
    assert (s['cars'], s['hivemind'], s['regular']) == (3, 2, 1)
    assert abs(s['hours'] - 4.4 / 3600.) < 1e-4 and s['cars_per_hour'] == round(3 / (4.4 / 3600.), 1)
    assert s['hivemind_share'] == round(2 / 3, 4) and s['queued_share'] == 1.0
    conn.edge.speed = {'before': 20.}
    for k in range(40):
        flow.tick(5.4 + .1 * k)
    assert flow.summary()['drop']['queued_share'] == .5


def test_default_bottlenecks_are_roads_of_the_la_model():
    import xml.etree.ElementTree as ET
    from pathlib import Path
    import pytest
    from traffic.bottleneck_flow import BOTTLENECKS
    net = Path(__file__).resolve().parents[1] / 'outputs/live-loop/la-sandbox-net-01/network.net.xml'
    if not net.exists():
        pytest.skip('the LA sandbox network is not built here')
    edges = {e.get('id'): e for e in ET.parse(net).getroot().iter('edge')}
    for name, spot in BOTTLENECKS.items():
        assert spot['past'] in edges and spot['before'] in edges, name
