"""Plan v17 step A1: a log of the nearby cars braking below -3 m/s^2, the merge gate's neighbour-braking limit.

The gate's sample (`neighbor_acceleration` in each decision's `v04_reward_audit.quality_sample`) is the lowest
acceleration of the cars around ours: front and rear in our lane and in both side lanes. It is computed in
environments/highway_flow_rl_v04_env.py (`_update_merge_metrics`), the base of the v14 environment the SUMO pool's
workers build. Whenever that sample is below the limit, the environment calls `log_neighbour_braking`, which appends
one record per car below the limit to the episode's neighbour-braking.jsonl: which car, where it is relative to ours,
whether it is one of our cars, its SUMO leader (a read-only query) and whether it is the rear car of the gap the
environment's gap plan merges our car into. Logging only: nothing in the step, its samples or the grades changes,
which plan v17's code check confirms with trace hashes.
"""
from __future__ import annotations

import json
from pathlib import Path

BRAKING_LOG_M_S2 = -3.
BRAKING_LOG = 'neighbour-braking.jsonl'


def neighbour_braking_records(time_s, agent, neighbors, accelerations, leaders, ours, *, in_lane_change=False,
                              gap_rear=None, limit=BRAKING_LOG_M_S2):
    """One record per nearby car braking below `limit`.

    neighbors: the context's {side: {'front'|'rear': neighbor or None}}; accelerations: {vehicle id: m/s^2};
    leaders: {vehicle id: (leader id or None, gap m or None)} from SUMO's getLeader; ours: the controlled cars;
    gap_rear: the rear car of the gap the environment's gap plan merges our car into, or None."""
    records = []
    for side in sorted(neighbors):
        for direction in sorted(neighbors[side]):
            n = neighbors[side][direction]
            if n is None or n.get('id') not in accelerations or accelerations[n['id']] >= limit:
                continue
            leader, gap = leaders.get(n['id']) or (None, None)
            records.append(dict(time_s=round(time_s, 3), agent=agent, braking=n['id'],
                                acceleration_m_s2=round(accelerations[n['id']], 4), side=side, position=direction,
                                bumper_gap_m=None if n.get('bumper_gap_m') is None else round(n['bumper_gap_m'], 3),
                                relative_speed_m_s=None if n.get('relative_speed_m_s') is None
                                else round(n['relative_speed_m_s'], 4),
                                braking_ours=n['id'] in ours, leader=leader,
                                leader_gap_m=None if gap is None else round(gap, 3),
                                leader_ours=leader in ours if leader else None, leader_is_agent=leader == agent,
                                agent_in_lane_change=bool(in_lane_change), gap_rear=gap_rear,
                                braking_is_gap_rear=bool(gap_rear) and n['id'] == gap_rear))
    return records


def log_neighbour_braking(env, agent, context, neighbor_ids, gap_rear=None):
    """Append the records for `agent`'s neighbours below the limit to the episode folder's log (env.directory)."""
    accelerations = {n: env.states[n]['acceleration'] for n in neighbor_ids if n in env.states}
    leaders = {}
    for vehicle, acceleration in accelerations.items():
        if acceleration < BRAKING_LOG_M_S2:
            found = env.conn.vehicle.getLeader(vehicle, 200.)
            leaders[vehicle] = (found[0], found[1]) if found and found[0] else (None, None)
    records = neighbour_braking_records(env.time, agent, context['neighbors'], accelerations, leaders,
                                        set(env.agents), in_lane_change=agent in getattr(env, 'maneuvers', {}),
                                        gap_rear=gap_rear)
    with open(Path(env.directory) / BRAKING_LOG, 'a', encoding='utf-8', newline='\n') as handle:
        for record in records:
            handle.write(json.dumps(record, sort_keys=True) + '\n')
    return len(records)
