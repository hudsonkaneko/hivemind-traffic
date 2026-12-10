"""The physics runner's own arithmetic (experiments/learned_driver_physics.py): the body-to-body clearance measure.
No simulator is started here."""
from experiments import learned_driver_physics as P


def test_body_from_a_sumo_pose():
    # x, y is the front bumper's centre; angle is clockwise from north: heading east, the body lies to the west
    body = P._body((0., 0., 90.), False)
    assert sorted((round(x, 2), round(y, 2)) for x, y in body) == [(-4.8, -0.9), (-4.8, 0.9), (0., -0.9), (0., 0.9)]
    assert max(y for _, y in P._body((0., 0., 90.), True)) == P.PHYSX_BODY_M[1] / 2


def test_distance_between_bodies():
    a = P._body((0., 0., 0.), False)                         # heading north, body from y = -4.8 to 0
    assert abs(P._apart(a, P._body((0., 10., 0.), False)) - 5.2) < 1e-9       # the car ahead: its rear is at 5.2
    assert abs(P._apart(a, P._body((3.2, -1., 0.), False)) - 1.4) < 1e-9      # the next lane: 3.2 less a width
    assert P._apart(a, P._body((0.5, -2., 0.), True)) == 0.                   # overlapping
    assert P._apart(a, P._body((1.8, 1.8, 90.), False)) > 0.                  # crossing ahead, clear of the corner


def test_clearance_counts_pairs_with_a_policy_car():
    poses = [(31., {'agent_0': (0., 0., 0.), 'agent_1': (0., 6., 0.), 'sumo_1': (3.2, -1., 0.), 'sumo_2': (60., 0., 0.)}),
             (31.1, {'agent_0': (0., 0., 0.), 'sumo_1': (0.5, -2., 0.)})]
    out = P.clearance(poses, {'agent_0', 'agent_1'})
    assert out['ours-ours'] == dict(least_m=1.0, touching_steps=0)            # 6 m ahead less a 5 m PhysX body
    assert out['ours-sumo']['least_m'] == 0. and out['ours-sumo']['touching_steps'] == 1
    assert out['pairs_under_half_m'] == [dict(cars=['agent_0', 'sumo_1'], least_m=0., t=31.1)]
