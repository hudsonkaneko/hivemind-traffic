"""Share sweep and window burden: the parts that need no SUMO run."""
import math
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from experiments import share_sweep as SW                       # noqa: E402
from traffic.window_burden import WindowBurden, paired          # noqa: E402


def test_assignment_is_nested_and_exact():
    eligible = [f'sandbox_{k}' for k in range(200)]
    prev = set()
    for share in (0, 10, 25, 50, 75, 100):
        k = SW.treated_count(share, 200)
        got = SW.nested_treated(eligible, 3, k)
        assert len(got) == k == math.floor(share / 100 * 200 + .5)
        assert prev <= set(got)
        prev = set(got)
    assert SW.nested_treated(eligible, 3, 50) != SW.nested_treated(eligible, 4, 50)
    assert SW.nested_treated(eligible[:10], 3, 50) == SW.nested_treated(eligible[:10], 3, 10)   # capped


def test_cells_share_zero_once_per_seed():
    c = SW.cells(range(1, 3), (0, 25, 100), SW.ARMS)
    assert len(c) == 2 * (1 + 2 * len(SW.ARMS))
    assert sum(1 for x in c if x[1] == 0) == 2


class FakeConn:
    def __init__(self):
        self.on = set()
        self.vehicle = SimpleNamespace(getIDList=lambda: sorted(self.on))
        self.simulation = SimpleNamespace(getStartingTeleportIDList=lambda: [], getEndingTeleportIDList=lambda: [])


def test_window_burden_counts_unfinished_and_never_placed(tmp_path):
    rows = [dict(slot='sandbox_0', vehicle_id='agent_0'), dict(slot='sandbox_1', vehicle_id='sumo_1'),
            dict(slot='sandbox_2', vehicle_id='refused:sandbox_2')]
    conn = FakeConn()
    conn.on = {'agent_0', 'sumo_1'}
    wb = WindowBurden(rows, placed=['agent_0', 'sumo_1'], treated=['agent_0'], legs=2)
    leg = lambda k: SimpleNamespace(leg=k, end_t=1.)
    for t10 in range(1, 101):
        t = t10 / 10
        if t10 == 30:
            wb.on_leg('end', 'agent_0', leg(0))          # first goal: not the trip's end
        if t10 == 41:
            wb.on_leg('end', 'agent_0', leg(1))          # second goal: done, stamped at the next whole second (5 s)
        wb.tick(t, conn)
    s = wb.close(10., tmp_path)
    # agent_0: 5 s; sumo_1: unfinished, 10 s; the refused car: never entered, 10 s
    assert s['J_s'] == 25. and s['B_s'] == 30. and s['requests'] == 3
    assert s['completed'] == 1 and s['waiting'] == 1 and s['active'] == 1
    assert s['J_treated_s'] == 5. and s['J_untreated_s'] == 20.
    base = dict(s, J_s=28.)
    c = paired(base, s)
    assert math.isclose(c['D_s_per_request'], 1.) and math.isclose(c['x'], .1)
