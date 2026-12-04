# Hive-mind benchmark step sd-01 (ledger phase hivemind-14)

Development rows and this track's own rows, SUMO only. Gate counts and movement are side by side. "Against v12" is the same row and seed under expert v12: negative seconds are sooner.

- **Charged:** 344.9 s and 679,616 decisions, 282 episodes on 16 workers (complete).

## rule:expert-v12

**v15-development** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

**v15-development: v05-validation-i110-merge** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

## rule:hivemind-v05

**hivemind-train** (140 rows)

- Gates passed: option 1 114, approved rule 111, v15 rules 103, recorded 101.
- Safety events: cut_ins 3, stops 2.
- Calls: 303 asked, 69 confirmed, 34 done, 224 declined, 7 ended by the helper, 17 timed out, 21 cancelled, 0 not worth it.
- Who paid, over 69 measured calls: helpers 55.68 s, the cars behind them 1.02 s (18 of them background cars, 1.57 s); hardest braking -4.336 m/s² by a helper and -4.5 m/s² behind one.

**hivemind-train: A2-adams-12of16** (20 rows)

- Gates passed: option 1 20, approved rule 19, v15 rules 19, recorded 19.
- Safety events: none.
- Calls: 59 asked, 6 confirmed, 2 done, 50 declined, 1 ended by the helper, 0 timed out, 6 cancelled, 0 not worth it.
- Who paid, over 6 measured calls: helpers 1.4 s, the cars behind them -0.02 s (2 of them background cars, 0.05 s); hardest braking -1.0 m/s² by a helper and -4.062 m/s² behind one.

**hivemind-train: A2-adams-4of16** (20 rows)

- Gates passed: option 1 17, approved rule 17, v15 rules 17, recorded 17.
- Safety events: stops 2.
- Calls: 18 asked, 5 confirmed, 3 done, 12 declined, 1 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 5 measured calls: helpers 4.4 s, the cars behind them 1.06 s (2 of them background cars, 0.2 s); hardest braking -1.567 m/s² by a helper and -4.062 m/s² behind one.

**hivemind-train: A2-adams-8of16** (20 rows)

- Gates passed: option 1 18, approved rule 17, v15 rules 17, recorded 16.
- Safety events: cut_ins 1.
- Calls: 38 asked, 8 confirmed, 5 done, 28 declined, 1 ended by the helper, 0 timed out, 4 cancelled, 0 not worth it.
- Who paid, over 8 measured calls: helpers 5.16 s, the cars behind them 0.7 s (4 of them background cars, 0.25 s); hardest braking -1.483 m/s² by a helper and -4.5 m/s² behind one.

**hivemind-train: A2-pasadena-12of16** (20 rows)

- Gates passed: option 1 14, approved rule 14, v15 rules 11, recorded 11.
- Safety events: none.
- Calls: 48 asked, 4 confirmed, 2 done, 42 declined, 0 ended by the helper, 0 timed out, 4 cancelled, 0 not worth it.
- Who paid, over 4 measured calls: helpers 2.1 s, the cars behind them 0.18 s (0 of them background cars, 0 s); hardest braking -4.336 m/s² by a helper and -3.052 m/s² behind one.

**hivemind-train: A2-pasadena-4of16** (20 rows)

- Gates passed: option 1 18, approved rule 17, v15 rules 14, recorded 14.
- Safety events: none.
- Calls: 18 asked, 5 confirmed, 3 done, 13 declined, 0 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 5 measured calls: helpers 3.94 s, the cars behind them 0.29 s (2 of them background cars, 0.31 s); hardest braking -4.336 m/s² by a helper and -1.522 m/s² behind one.

**hivemind-train: A2-pasadena-8of16** (20 rows)

- Gates passed: option 1 14, approved rule 14, v15 rules 12, recorded 12.
- Safety events: cut_ins 2.
- Calls: 26 asked, 5 confirmed, 4 done, 19 declined, 0 ended by the helper, 0 timed out, 3 cancelled, 0 not worth it.
- Who paid, over 5 measured calls: helpers 3.72 s, the cars behind them 0.22 s (1 of them background cars, 0.06 s); hardest braking -4.336 m/s² by a helper and -3.052 m/s² behind one.

**hivemind-train: A5-i110-8of16** (20 rows)

- Gates passed: option 1 13, approved rule 13, v15 rules 13, recorded 12.
- Safety events: none.
- Calls: 96 asked, 36 confirmed, 15 done, 60 declined, 4 ended by the helper, 17 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 36 measured calls: helpers 34.95 s, the cars behind them -1.41 s (7 of them background cars, 0.69 s); hardest braking -1.0 m/s² by a helper and -4.5 m/s² behind one.

## rule:hivemind-v05-sensors

**hivemind-train** (140 rows)

- Gates passed: option 1 73, approved rule 69, v15 rules 64, recorded 57.
- Safety events: cut_ins 8, emergencies 2, free_road_stops 9, override_episodes 73, stops 26.
- Calls: 328 asked, 71 confirmed, 33 done, 250 declined, 8 ended by the helper, 17 timed out, 20 cancelled, 0 not worth it.
- Who paid, over 71 measured calls: helpers 54.08 s, the cars behind them -3.23 s (6 of them background cars, -0.07 s); hardest braking -4.315 m/s² by a helper and -3.032 m/s² behind one.

**hivemind-train: A2-adams-12of16** (20 rows)

- Gates passed: option 1 16, approved rule 15, v15 rules 15, recorded 14.
- Safety events: cut_ins 1, override_episodes 3, stops 1.
- Calls: 58 asked, 6 confirmed, 2 done, 51 declined, 1 ended by the helper, 0 timed out, 4 cancelled, 0 not worth it.
- Who paid, over 6 measured calls: helpers 1.42 s, the cars behind them -0.07 s (1 of them background cars, 0.01 s); hardest braking -1.0 m/s² by a helper and -0.86 m/s² behind one.

**hivemind-train: A2-adams-4of16** (20 rows)

- Gates passed: option 1 9, approved rule 8, v15 rules 8, recorded 8.
- Safety events: cut_ins 3, emergencies 2, free_road_stops 3, override_episodes 9, stops 9.
- Calls: 23 asked, 4 confirmed, 1 done, 18 declined, 1 ended by the helper, 0 timed out, 3 cancelled, 0 not worth it.
- Who paid, over 4 measured calls: helpers 2.31 s, the cars behind them -0.57 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.502 m/s² behind one.

**hivemind-train: A2-adams-8of16** (20 rows)

- Gates passed: option 1 11, approved rule 10, v15 rules 10, recorded 7.
- Safety events: cut_ins 1, free_road_stops 2, override_episodes 13, stops 6.
- Calls: 42 asked, 7 confirmed, 3 done, 35 declined, 1 ended by the helper, 0 timed out, 3 cancelled, 0 not worth it.
- Who paid, over 7 measured calls: helpers 3.54 s, the cars behind them -0.62 s (1 of them background cars, 0.0 s); hardest braking -1.391 m/s² by a helper and -1.502 m/s² behind one.

**hivemind-train: A2-pasadena-12of16** (20 rows)

- Gates passed: option 1 11, approved rule 11, v15 rules 10, recorded 10.
- Safety events: free_road_stops 3, override_episodes 4, stops 5.
- Calls: 51 asked, 5 confirmed, 3 done, 43 declined, 0 ended by the helper, 0 timed out, 5 cancelled, 0 not worth it.
- Who paid, over 5 measured calls: helpers 2.21 s, the cars behind them 0.17 s (0 of them background cars, 0 s); hardest braking -4.315 m/s² by a helper and -3.032 m/s² behind one.

**hivemind-train: A2-pasadena-4of16** (20 rows)

- Gates passed: option 1 12, approved rule 12, v15 rules 9, recorded 7.
- Safety events: cut_ins 1, override_episodes 6, stops 3.
- Calls: 24 asked, 5 confirmed, 3 done, 19 declined, 0 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 5 measured calls: helpers 2.72 s, the cars behind them -0.01 s (0 of them background cars, 0 s); hardest braking -4.315 m/s² by a helper and -1.224 m/s² behind one.

**hivemind-train: A2-pasadena-8of16** (20 rows)

- Gates passed: option 1 10, approved rule 9, v15 rules 8, recorded 7.
- Safety events: cut_ins 2, free_road_stops 1, override_episodes 12, stops 2.
- Calls: 30 asked, 6 confirmed, 5 done, 22 declined, 0 ended by the helper, 0 timed out, 3 cancelled, 0 not worth it.
- Who paid, over 6 measured calls: helpers 3.88 s, the cars behind them -0.05 s (0 of them background cars, 0 s); hardest braking -4.315 m/s² by a helper and -3.032 m/s² behind one.

**hivemind-train: A5-i110-8of16** (20 rows)

- Gates passed: option 1 4, approved rule 4, v15 rules 4, recorded 4.
- Safety events: override_episodes 26.
- Calls: 100 asked, 38 confirmed, 16 done, 62 declined, 5 ended by the helper, 17 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 38 measured calls: helpers 38.01 s, the cars behind them -2.09 s (4 of them background cars, -0.08 s); hardest braking -1.0 m/s² by a helper and -1.0 m/s² behind one.

