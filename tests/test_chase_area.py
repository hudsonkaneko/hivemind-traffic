"""The follow and chase cameras stay on hivemind cars inside the LA model's detailed interchange (--chase-area)."""
import math

from scripts.live_isaac_viewer import CHASE_PICK_HALF_M, DETAIL_HALF_M, in_detail, pick_follow

EAST, WEST = 0., math.pi


def test_old_rule_kept_with_detail_off():
    cars = {'h1': (1200., 0., 10., EAST, 1), 'h2': (10., 0., 5., EAST, 1), 's1': (0., 0., 0., EAST, 0)}
    assert pick_follow(cars, None, detail=False) == 'h1'          # first hivemind id, out on a loop
    assert pick_follow(cars, 'h1', detail=False) == 'h1'


def test_current_car_kept_while_inside_then_dropped_on_the_loop():
    cars = {'h1': (600., 0., 5., EAST, 1), 'h2': (-300., 0., 5., EAST, 1)}
    assert pick_follow(cars, 'h1') == 'h1'                         # inside 700 m: keep it, even past the pick box
    cars['h1'] = (DETAIL_HALF_M + 5., 0., 5., EAST, 1)            # drove out onto a loop
    assert pick_follow(cars, 'h1') == 'h2'


def test_prefers_inbound_car_farthest_from_centre():
    cars = {'out': (400., 0., 5., EAST, 1),       # heading away from the centre
            'in_near': (100., 0., 5., WEST, 1),   # inbound, near the centre
            'in_far': (0., -450., 5., math.pi / 2, 1),   # inbound (north), far: the longest stay
            'loop': (900., 900., 20., WEST, 1),   # on a loop
            'sumo': (-450., 0., 5., EAST, 0)}     # not hivemind
    assert pick_follow(cars, None) == 'in_far'


def test_falls_back_when_nothing_inside():
    cars = {'b': (900., 0., 5., EAST, 1), 'a': (-900., 0., 5., EAST, 1)}
    assert pick_follow(cars, None) == 'a'
    assert pick_follow({}, None) is None
    assert pick_follow({'s': (0., 0., 0., EAST, 0)}, None) == 's'


def test_boxes():
    assert in_detail(DETAIL_HALF_M, -DETAIL_HALF_M) and not in_detail(DETAIL_HALF_M + .1, 0.)
    assert CHASE_PICK_HALF_M < DETAIL_HALF_M
