"""Plan v17 step A1: the neighbour-braking log's records (environments/highway_merge_v15_env.neighbour_braking_records),
on a made-up set of neighbours. No SUMO."""
from environments.highway_merge_v15_env import BRAKING_LOG_M_S2, neighbour_braking_records


def _n(vid, gap, rel):
    return dict(id=vid, bumper_gap_m=gap, relative_speed_m_s=rel)


NEIGHBORS = dict(own=dict(front=_n('main_3', 12.5, -1.25), rear=None),
                 left=dict(front=_n('agent_2', 4.0, 0.5), rear=_n('main_7', 8.123456, 2.0)),
                 right=dict(front=None, rear=_n('main_9', 30.0, 0.0)))
ACCELERATIONS = {'main_3': -3.2, 'agent_2': -1.0, 'main_7': -4.5, 'main_9': -2.99}
LEADERS = {'main_3': ('main_1', 20.0), 'main_7': ('agent_0', 6.5)}


def test_only_cars_below_the_limit_are_logged():
    records = neighbour_braking_records(12.30001, 'agent_0', NEIGHBORS, ACCELERATIONS, LEADERS,
                                        {'agent_0', 'agent_2'}, in_lane_change=True, gap_rear='main_7')
    assert BRAKING_LOG_M_S2 == -3.
    assert [r['braking'] for r in records] == ['main_7', 'main_3']     # sides sorted: left, own; then direction
    rear = records[0]
    assert rear == dict(time_s=12.3, agent='agent_0', braking='main_7', acceleration_m_s2=-4.5, side='left',
                        position='rear', bumper_gap_m=8.123, relative_speed_m_s=2.0, braking_ours=False,
                        leader='agent_0', leader_gap_m=6.5, leader_ours=True, leader_is_agent=True,
                        agent_in_lane_change=True, gap_rear='main_7', braking_is_gap_rear=True)
    front = records[1]
    assert (front['side'], front['position'], front['leader'], front['leader_ours'], front['leader_is_agent'],
            front['braking_is_gap_rear']) == ('own', 'front', 'main_1', False, False, False)


def test_no_leader_and_no_gap_plan():
    records = neighbour_braking_records(1.0, 'agent_5', dict(own=dict(front=_n('main_3', 5.0, 0.0), rear=None)),
                                        {'main_3': -3.5}, {}, {'agent_5'})
    assert len(records) == 1
    r = records[0]
    assert (r['leader'], r['leader_gap_m'], r['leader_ours'], r['gap_rear'], r['braking_is_gap_rear'],
            r['agent_in_lane_change']) == (None, None, None, None, False, False)


def test_nothing_below_the_limit():
    assert neighbour_braking_records(1.0, 'agent_0', NEIGHBORS, {k: -2.0 for k in ACCELERATIONS}, LEADERS,
                                     {'agent_0'}) == []
