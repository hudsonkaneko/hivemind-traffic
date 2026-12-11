"""Spatial culling: no gap planning around a merge that is still far ahead (changes driving slightly; see below).

Hudson, December 11, 2026: "just build the one that skips planning for cars far from merge".

On the whole model a policy car's route is planned 14 ways ahead, so most policy cars have a give-way entry
(a merge) somewhere ahead of them, often kilometres away. For every such car, every step, the merge context
(traffic/highway_flow_context.merge_context) projects every car within FOCUS_M onto that merge's lane to find the
car in front of and behind its slot, and v14's gap plan then tries three slots x three horizons x 17 speeds to line
the car up with that slot. At 2,000 cars this was about 13% (merge context) plus 7% (gap plan) of a step.

The gap plan looks at most 10 s ahead (its longest preparation horizon) plus a 3.1 s crossing window: at the
sandbox's speed cap (26.8 m/s) that is 351 m. Lining up for a slot at a merge farther away than that is planning
for gaps that will not be there when the car arrives. So, when the merge's stop line is more than FAR_MERGE_M ahead
(600 m: the plan's reach, plus 120 m of gap search on each side, rounded up), the merge context keeps everything
it reports about the merge (lane, distance, visibility, active) but does not search for the slot's front and rear
cars: front = rear = None. The gap plan then has one slot instead of three and no gap to fit, so it aims at the
road's own speed target, as on a road with no merge. Inside FAR_MERGE_M everything is as before.

What this changes: a policy car more than 600 m before a merge no longer slows down or speeds up to match a slot
around the merge. Everything else, including the rule driver's own gap selection at the stop line (it reads the
lane and distance, not these neighbours), stays as it was. The effect on driving and the metrics is measured in
documentation/vectorization-plan-v01.md ("Spatial culling").

`install()` replaces highway_flow_context.merge_context for this process only (traffic/la_sandbox._install, when
FAR_MERGE_M is not None). No environment file is edited.
"""
from __future__ import annotations

import math

FAR_MERGE_M = 600.
_ORIGINAL = {}
COUNTS = dict(entries=0, culled=0)


def install(far_m=FAR_MERGE_M):
    import traffic.highway_flow_context as F
    if getattr(F.merge_context, 'culled', False):
        return
    original = F.merge_context
    _ORIGINAL['merge_context'] = original

    def merge_context(graph, ego, states):
        """highway_flow_context.merge_context, line for line, with the slot search skipped beyond `far_m`."""
        reachable = graph.distances(ego['lane_id'], ego['lane_position'], ego['route'])
        entries = [(d + graph.lanes[lane]['length'], lane, graph.yield_entries[lane])
                   for lane, d in reachable.items() if lane in graph.yield_entries]
        if not entries:
            result = F.merge_target_context(graph, ego, states)
            if graph.lanes[ego['lane_id']]['internal'] and result['lane_delta'] == 0:
                result = dict(result, known=False, front=None, rear=None)
            return dict(result, minor_link_visibility_m=0., entry_active=False)
        distance, source, entry = min(entries, key=lambda value: value[0])
        visibility = entry['visibility_m']
        if not math.isfinite(visibility) or not .1 < visibility <= 200.:
            raise ValueError('Flow contract supports declared visibility in (0.1,200] m')
        if entry['stop_offset_m'] > .1 + 1e-8:
            raise ValueError('Flow contract requires explicitly modeled default stop offset')
        anchor = entry['target']
        if anchor not in reachable:
            raise ValueError('Minor link target absent from connected route')
        ego_progress = -reachable[anchor]
        front, rear = [], []
        COUNTS['entries'] += 1
        if distance > far_m:
            COUNTS['culled'] += 1
            listed = ()
        else:
            listed = sorted(states.items())
        for vid, other in listed:
            if vid == ego['id']:
                continue
            progress = F._signed_progress(graph, anchor, other, ego['route'], max(400., abs(ego_progress) + 130.))
            if progress is None:
                continue
            delta = progress - ego_progress
            gap = max(0., delta - other['length']) if delta >= 0. else max(0., -delta - ego['length'])
            if gap <= 120.:
                (front if delta >= 0. else rear).append((gap, vid, other['speed'] - ego['speed']))

        def nearest(values):
            if not values:
                return None
            gap, vid, speed = min(values)
            return dict(id=vid, bumper_gap_m=gap, relative_speed_m_s=speed)
        return dict(known=True, target_lane=anchor, target_index=graph.lanes[anchor]['index'],
                    lane_delta=0, distance_to_start_m=max(0., distance), front=nearest(front), rear=nearest(rear),
                    target_speed_limit=graph.speed_limits[anchor], projection='shared_entry_stopline',
                    source_lane=source, minor_link_visibility_m=visibility, entry_active=True)
    merge_context.culled = True
    F.merge_context = merge_context
