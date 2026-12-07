"""The merge-slot driver, the band driver and the reference probe (not adopted; kept for the record)."""
import pytest

from traffic import band_driver as B
from traffic import reference_probe as R
from traffic import slot_driver as S
from traffic import hivemind_ghost as G


def test_arrival_reads_the_motion():
    motion = [(0., 0., 10.), (1., 10., 10.), (2., 20., 12.), (3., 32., 12.)]
    assert S.arrival(motion, 15.) == (2., 12.)
    assert S.arrival(motion, 40.) is None


def test_ghost_gap():
    # a rear car 100 m from the point; the ramp car arrives in 4 s at 10 m/s and is 5 m long
    assert S.ghost_gap(100., 4., 10., 5.) == pytest.approx(55.)
    assert S.ghost_gap(100., -1., 10., 5.) == pytest.approx(95.)    # arrival already passed: the ghost is at the point


def test_needed_brake_zero_when_far_and_none_when_close():
    assert S.needed_brake(200., 15., 3., 15., 5., 2.5) == 0.
    assert S.needed_brake(20., 15., 3., 15., 5., 2.5) is None
    assert S.needed_brake(65., 15., 3., 15., 5., 2.5) == pytest.approx(1.4)     # closer needs more
    assert S.needed_brake(75., 15., 3., 15., 5., 2.5) == pytest.approx(.3)


def test_bound_term_limits():
    term, inside = S.bound_term(15., 5., 15.)                       # far inside the following gap
    assert inside and term == pytest.approx(-S.SETTINGS['safety_m_s2'])
    term, inside = S.bound_term(15., G.guard_gap(15., 15.) + 1., 15.)
    assert not inside and term >= -S.SETTINGS['bound_m_s2']


def test_rear_of_follows_the_plan():
    stream = ['a', 'b', 'c']
    assert B.rear_of(dict(slot='between', rear_id='b'), stream) == 'b'
    assert B.rear_of(dict(slot='behind_rear', front_id='b'), stream) == 'c'
    assert B.rear_of(dict(slot='behind_rear', front_id='c'), stream) is None
    assert B.rear_of(dict(slot='behind_rear', front_id='x'), stream) is None


def test_registered_and_settings_checked():
    from experiments import hivemind_pool as H
    for driver in (S.DRIVER, B.DRIVER, R.DRIVER):
        assert driver in H.DRIVERS
    with pytest.raises(ValueError):
        S.RuleExpert(lambda: None, settings=dict(nope=1))
    with pytest.raises(ValueError):
        B.RuleExpert(lambda: None, settings=dict(nope=1))
