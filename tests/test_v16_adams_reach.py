"""experiments/v16_adams_reach.py: the exact optimistic pass check (no SUMO run)."""
import pytest

from experiments import v16_adams_reach as A


def test_a_straight_road_gives_the_closed_form_pass_time():
    points = [(0., -100.), (0., -300.)]                       # 200 m toward -y; the leader leaves after 20 s
    leave, when, car = A.earliest_pass(points, 0., 10., {'near': (0., 0.)})
    assert leave == pytest.approx(20.)
    assert when == pytest.approx(110. / (A.CAP - 10.), abs=.02) and car == 'near'   # 0 - cap t < -100 - 10 t - 10
    assert A.earliest_pass(points, 0., 10., {'far': (0., 300.)})[1:] == (None, None)     # needs 24.4 s


def test_a_car_starts_from_its_first_record_not_from_zero():
    points = [(0., -100.), (0., -300.)]
    on_time = A.earliest_pass(points, 0., 10., {'a': (0., 0.)})[1]
    late = A.earliest_pass(points, 0., 10., {'a': (1., 0.)})[1]
    assert late == pytest.approx(on_time + A.CAP / (A.CAP - 10.), abs=.02)       # 1 s later at the same spot


def test_the_leader_path_takes_the_junction_lane(tmp_path):
    net = tmp_path / 'net.xml'
    net.write_text(
        '<net>'
        '<edge id="sb4"><lane id="sb4_0" shape="0,0 0,-100"/></edge>'
        '<edge id=":n4_0" function="internal"><lane id=":n4_0_0" shape="0,-100 3,-104"/></edge>'
        '<edge id="sb5"><lane id="sb5_0" shape="3,-104 3,-204"/></edge>'
        '<connection from="sb4" to="sb5" fromLane="0" toLane="0" via=":n4_0_0"/>'
        '<connection from=":n4_0" to="sb5" fromLane="0" toLane="0"/>'
        '</net>', encoding='utf-8')
    seq, points = A.leader_path(net, 'sb4_0')
    assert seq == ['sb4_0', ':n4_0_0', 'sb5_0']
    assert points == [(0., 0.), (0., -100.), (3., -104.), (3., -204.)]
    assert A._length(points) == pytest.approx(205.)
