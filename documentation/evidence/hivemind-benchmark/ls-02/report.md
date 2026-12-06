# Hive-mind benchmark step ls-02 (ledger phase hivemind-15)

Development rows and this track's own rows, SUMO only. Gate counts and movement are side by side. "Against v12" is the same row and seed under expert v12: negative seconds are sooner.

- **Charged:** 121.7 s and 358,620 decisions, 129 episodes on 16 workers (complete).

## rule:expert-v12

**v15-development** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

**v15-development: v05-validation-i110-merge** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

## rule:hivemind-v10-ramp

**la-sections-01** (127 rows)

- Gates passed: option 1 43 (v12 119; lost rows [0, 1, 2, 3, 5, 6, 7, 8, 9, 10, 11, 14, 15, 16, 17, 18, 19, 21, 22, 23, 24, 25, 27, 28, 29, 30, 31, 40, 42, 43, 44, 46, 47, 48, 49, 50, 51, 52, 54, 55, 57, 60, 61, 62, 63, 69, 70, 71, 80, 81, 82, 83, 85, 86, 87, 88, 89, 90, 91, 93, 94, 95, 96, 97, 98, 99, 101, 102, 103, 104, 105, 107, 108, 109, 110, 111]), approved rule 43 (v12 113; lost rows [0, 1, 2, 3, 5, 6, 7, 8, 9, 10, 11, 14, 15, 17, 18, 19, 21, 22, 23, 25, 28, 29, 30, 31, 40, 42, 43, 44, 46, 47, 48, 49, 50, 51, 52, 54, 55, 57, 60, 61, 62, 63, 69, 70, 71, 80, 81, 82, 83, 85, 86, 87, 88, 89, 90, 91, 93, 94, 95, 97, 98, 99, 101, 102, 103, 105, 108, 109, 110, 111]), v15 rules 43 (v12 102; gained rows [41, 65]; lost rows [0, 1, 2, 3, 5, 6, 7, 8, 9, 10, 11, 14, 15, 17, 18, 19, 21, 22, 23, 25, 28, 29, 30, 31, 40, 42, 43, 44, 47, 48, 50, 52, 55, 60, 61, 69, 80, 81, 82, 83, 85, 86, 87, 88, 89, 90, 91, 93, 94, 95, 97, 98, 99, 101, 102, 103, 105, 108, 109, 110, 111]), recorded 37 (v12 100; lost rows [0, 1, 2, 3, 4, 6, 7, 8, 9, 10, 11, 12, 14, 15, 17, 18, 19, 20, 21, 22, 23, 25, 28, 29, 30, 31, 40, 43, 44, 47, 48, 52, 55, 60, 61, 68, 69, 80, 81, 82, 83, 84, 86, 87, 88, 89, 90, 91, 92, 94, 95, 97, 98, 99, 100, 101, 102, 103, 105, 108, 109, 110, 111]).
- Safety events: collisions 1, cut_ins 11, emergencies 5, free_road_stops 15, override_episodes 103, stops 18 (v12: none).
- Rows whose driving differs from v12's: 127 of 127. Over those rows: 183 merging cars finished their merges -665.6 s in all, our cars spent -98.3 s below 5 m/s before merging, and made their last decisions +1181.1 s in all.
- Calls: 6 asked, 1 confirmed, 1 done, 5 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 3.48 s, the cars behind them 1.41 s (0 of them background cars, 0 s); hardest braking -3.0 m/s² by a helper and -3.193 m/s² behind one.

**la-sections-01: adams-following-8of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 8 (v12 8), recorded 8 (v12 8).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +7.9 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: adams-merge-12of16** (8 rows)

- Gates passed: option 1 1 (v12 8; lost rows [16, 17, 18, 19, 21, 22, 23]), approved rule 1 (v12 7; lost rows [17, 18, 19, 21, 22, 23]), v15 rules 1 (v12 7; lost rows [17, 18, 19, 21, 22, 23]), recorded 0 (v12 7; lost rows [17, 18, 19, 20, 21, 22, 23]).
- Safety events: free_road_stops 2, override_episodes 14, stops 3 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 18 merging cars finished their merges -70.5 s in all, our cars spent +60.4 s below 5 m/s before merging, and made their last decisions +215.8 s in all.
- Calls: 1 asked, 0 confirmed, 0 done, 1 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: adams-merge-16of16** (8 rows)

- Gates passed: option 1 0 (v12 7; lost rows [24, 25, 27, 28, 29, 30, 31]), approved rule 0 (v12 5; lost rows [25, 28, 29, 30, 31]), v15 rules 0 (v12 5; lost rows [25, 28, 29, 30, 31]), recorded 0 (v12 5; lost rows [25, 28, 29, 30, 31]).
- Safety events: override_episodes 2 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 24 merging cars finished their merges -184.9 s in all, our cars spent -176.0 s below 5 m/s before merging, and made their last decisions +120.2 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: adams-merge-4of16** (8 rows)

- Gates passed: option 1 1 (v12 8; lost rows [0, 1, 2, 3, 5, 6, 7]), approved rule 1 (v12 8; lost rows [0, 1, 2, 3, 5, 6, 7]), v15 rules 1 (v12 8; lost rows [0, 1, 2, 3, 5, 6, 7]), recorded 1 (v12 8; lost rows [0, 1, 2, 3, 4, 6, 7]).
- Safety events: cut_ins 2, emergencies 1, free_road_stops 1, override_episodes 6, stops 1 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 9 merging cars finished their merges +17.4 s in all, our cars spent +44.8 s below 5 m/s before merging, and made their last decisions +64.0 s in all.
- Calls: 1 asked, 0 confirmed, 0 done, 1 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: adams-merge-8of16** (8 rows)

- Gates passed: option 1 2 (v12 8; lost rows [8, 9, 10, 11, 14, 15]), approved rule 2 (v12 8; lost rows [8, 9, 10, 11, 14, 15]), v15 rules 2 (v12 8; lost rows [8, 9, 10, 11, 14, 15]), recorded 1 (v12 8; lost rows [8, 9, 10, 11, 12, 14, 15]).
- Safety events: cut_ins 2, override_episodes 12 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 12 merging cars finished their merges +21.7 s in all, our cars spent +40.7 s below 5 m/s before merging, and made their last decisions +125.5 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: centre-following-8of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 8 (v12 8), recorded 8 (v12 8).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +9.5 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: centre-merge-12of16** (8 rows)

- Gates passed: option 1 1 (v12 8; lost rows [96, 97, 98, 99, 101, 102, 103]), approved rule 1 (v12 7; lost rows [97, 98, 99, 101, 102, 103]), v15 rules 1 (v12 7; lost rows [97, 98, 99, 101, 102, 103]), recorded 0 (v12 7; lost rows [97, 98, 99, 100, 101, 102, 103]).
- Safety events: collisions 1, cut_ins 2, emergencies 4, free_road_stops 1, override_episodes 10, stops 1 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 13 merging cars finished their merges -77.2 s in all, our cars spent +14.1 s below 5 m/s before merging, and made their last decisions -145.7 s in all.
- Calls: 1 asked, 0 confirmed, 0 done, 1 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: centre-merge-16of16** (8 rows)

- Gates passed: option 1 0 (v12 7; lost rows [104, 105, 107, 108, 109, 110, 111]), approved rule 0 (v12 5; lost rows [105, 108, 109, 110, 111]), v15 rules 0 (v12 5; lost rows [105, 108, 109, 110, 111]), recorded 0 (v12 5; lost rows [105, 108, 109, 110, 111]).
- Safety events: override_episodes 1 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 23 merging cars finished their merges -181.0 s in all, our cars spent -179.5 s below 5 m/s before merging, and made their last decisions +87.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: centre-merge-4of16** (8 rows)

- Gates passed: option 1 1 (v12 8; lost rows [80, 81, 82, 83, 85, 86, 87]), approved rule 1 (v12 8; lost rows [80, 81, 82, 83, 85, 86, 87]), v15 rules 1 (v12 8; lost rows [80, 81, 82, 83, 85, 86, 87]), recorded 1 (v12 8; lost rows [80, 81, 82, 83, 84, 86, 87]).
- Safety events: cut_ins 1, override_episodes 5 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 9 merging cars finished their merges +25.6 s in all, our cars spent +33.6 s below 5 m/s before merging, and made their last decisions +41.4 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: centre-merge-8of16** (8 rows)

- Gates passed: option 1 1 (v12 8; lost rows [88, 89, 90, 91, 93, 94, 95]), approved rule 1 (v12 8; lost rows [88, 89, 90, 91, 93, 94, 95]), v15 rules 1 (v12 8; lost rows [88, 89, 90, 91, 93, 94, 95]), recorded 1 (v12 8; lost rows [88, 89, 90, 91, 92, 94, 95]).
- Safety events: cut_ins 1, override_episodes 12 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 10 merging cars finished their merges +3.0 s in all, our cars spent +125.9 s below 5 m/s before merging, and made their last decisions +152.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: nwloop-following-8of16** (7 rows)

- Gates passed: option 1 7 (v12 7), approved rule 7 (v12 7), v15 rules 7 (v12 7), recorded 7 (v12 7).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 7 of 7. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +3.9 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: pasadena-following-8of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 8 (v12 8), recorded 8 (v12 8).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +7.2 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: pasadena-merge-12of16** (8 rows)

- Gates passed: option 1 0 (v12 5; lost rows [57, 60, 61, 62, 63]), approved rule 0 (v12 5; lost rows [57, 60, 61, 62, 63]), v15 rules 0 (v12 2; lost rows [60, 61]), recorded 0 (v12 2; lost rows [60, 61]).
- Safety events: free_road_stops 4, override_episodes 12, stops 4 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 20 merging cars finished their merges -60.4 s in all, our cars spent +2.2 s below 5 m/s before merging, and made their last decisions +178.7 s in all.
- Calls: 2 asked, 0 confirmed, 0 done, 2 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: pasadena-merge-16of16** (8 rows)

- Gates passed: option 1 2 (v12 5; lost rows [69, 70, 71]), approved rule 2 (v12 5; lost rows [69, 70, 71]), v15 rules 2 (v12 2; gained rows [65]; lost rows [69]), recorded 0 (v12 2; lost rows [68, 69]).
- Safety events: override_episodes 2, stops 1 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 24 merging cars finished their merges -148.0 s in all, our cars spent -136.3 s below 5 m/s before merging, and made their last decisions +124.5 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: pasadena-merge-4of16** (8 rows)

- Gates passed: option 1 2 (v12 8; lost rows [40, 42, 43, 44, 46, 47]), approved rule 2 (v12 8; lost rows [40, 42, 43, 44, 46, 47]), v15 rules 2 (v12 6; gained rows [41]; lost rows [40, 42, 43, 44, 47]), recorded 1 (v12 5; lost rows [40, 43, 44, 47]).
- Safety events: cut_ins 1, free_road_stops 2, override_episodes 8, stops 3 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 9 merging cars finished their merges +22.1 s in all, our cars spent +42.0 s below 5 m/s before merging, and made their last decisions +66.7 s in all.
- Calls: 1 asked, 1 confirmed, 1 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 3.48 s, the cars behind them 1.41 s (0 of them background cars, 0 s); hardest braking -3.0 m/s² by a helper and -3.193 m/s² behind one.

**la-sections-01: pasadena-merge-8of16** (8 rows)

- Gates passed: option 1 1 (v12 8; lost rows [48, 49, 50, 51, 52, 54, 55]), approved rule 1 (v12 8; lost rows [48, 49, 50, 51, 52, 54, 55]), v15 rules 1 (v12 5; lost rows [48, 50, 52, 55]), recorded 1 (v12 4; lost rows [48, 52, 55]).
- Safety events: cut_ins 2, free_road_stops 5, override_episodes 19, stops 5 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 12 merging cars finished their merges -33.4 s in all, our cars spent +29.8 s below 5 m/s before merging, and made their last decisions +122.5 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

