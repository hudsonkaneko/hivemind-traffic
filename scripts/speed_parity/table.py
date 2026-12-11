import json, sys, analyze as A
_, ts = A.slots_of(sys.argv[1]); p0 = A.load('p0')
print('SUMO-driven same slots', A.fuel('p0', ts)['hive'])
for n in sys.argv[1:]:
    o = A.summarize(n, ref_rows=p0)
    e=json.load(open(A.B/n/'cell'/'run.json')); e=e.get('extra',e); s=e['safety']
    f=A.fuel(n)
    print(f"{n}: same-slot {o['same_slots_here_vs_p0_mph'][0]:.1f} vs {o['same_slots_here_vs_p0_mph'][1]:.1f} | SUMO cars {o['other_slots_here_vs_p0_mph'][0]:.1f} vs {o['other_slots_here_vs_p0_mph'][1]:.1f} | coll {s['collisions']} | hard brakes/1k hive {s['hivemind']['hard_brakes_per_1k']} sumo {s['regular']['hard_brakes_per_1k']} | peak {s['hivemind']['peak_decel_m_s2']} | standing60 {s['hivemind'].get('cars_standing_over_60s')} | fuel hive {f['hive']} rest {f['rest']}")
