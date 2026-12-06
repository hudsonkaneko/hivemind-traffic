# Hive-mind benchmark step ls-01 (ledger phase hivemind-15)

Development rows and this track's own rows, SUMO only. Gate counts and movement are side by side. "Against v12" is the same row and seed under expert v12: negative seconds are sooner.

- **Charged:** 328.8 s and 1,269,054 decisions, 383 episodes on 16 workers (failed).

## rule:expert-v12

**la-sections-01** (127 rows)

- Gates passed: option 1 119, approved rule 113, v15 rules 102, recorded 100.
- Safety events: none.

**v15-development** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

**la-sections-01: adams-following-8of16** (8 rows)

- Gates passed: option 1 8, approved rule 8, v15 rules 8, recorded 8.
- Safety events: none.

**la-sections-01: adams-merge-12of16** (8 rows)

- Gates passed: option 1 8, approved rule 7, v15 rules 7, recorded 7.
- Safety events: none.

**la-sections-01: adams-merge-16of16** (8 rows)

- Gates passed: option 1 7, approved rule 5, v15 rules 5, recorded 5.
- Safety events: none.

**la-sections-01: adams-merge-4of16** (8 rows)

- Gates passed: option 1 8, approved rule 8, v15 rules 8, recorded 8.
- Safety events: none.

**la-sections-01: adams-merge-8of16** (8 rows)

- Gates passed: option 1 8, approved rule 8, v15 rules 8, recorded 8.
- Safety events: none.

**la-sections-01: centre-following-8of16** (8 rows)

- Gates passed: option 1 8, approved rule 8, v15 rules 8, recorded 8.
- Safety events: none.

**la-sections-01: centre-merge-12of16** (8 rows)

- Gates passed: option 1 8, approved rule 7, v15 rules 7, recorded 7.
- Safety events: none.

**la-sections-01: centre-merge-16of16** (8 rows)

- Gates passed: option 1 7, approved rule 5, v15 rules 5, recorded 5.
- Safety events: none.

**la-sections-01: centre-merge-4of16** (8 rows)

- Gates passed: option 1 8, approved rule 8, v15 rules 8, recorded 8.
- Safety events: none.

**la-sections-01: centre-merge-8of16** (8 rows)

- Gates passed: option 1 8, approved rule 8, v15 rules 8, recorded 8.
- Safety events: none.

**la-sections-01: nwloop-following-8of16** (7 rows)

- Gates passed: option 1 7, approved rule 7, v15 rules 7, recorded 7.
- Safety events: none.

**la-sections-01: pasadena-following-8of16** (8 rows)

- Gates passed: option 1 8, approved rule 8, v15 rules 8, recorded 8.
- Safety events: none.

**la-sections-01: pasadena-merge-12of16** (8 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 2, recorded 2.
- Safety events: none.

**la-sections-01: pasadena-merge-16of16** (8 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 2, recorded 2.
- Safety events: none.

**la-sections-01: pasadena-merge-4of16** (8 rows)

- Gates passed: option 1 8, approved rule 8, v15 rules 6, recorded 5.
- Safety events: none.

**la-sections-01: pasadena-merge-8of16** (8 rows)

- Gates passed: option 1 8, approved rule 8, v15 rules 5, recorded 4.
- Safety events: none.

**v15-development: v05-validation-i110-merge** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

## rule:hivemind-v05

**la-sections-01** (127 rows)

- Gates passed: option 1 117 (v12 119; gained rows [26, 66]; lost rows [18, 63, 96, 98]), approved rule 113 (v12 113; gained rows [16, 24, 66]; lost rows [18, 63, 98]), v15 rules 103 (v12 102; gained rows [16, 24, 66]; lost rows [18, 98]), recorded 100 (v12 100; gained rows [16, 24]; lost rows [18, 98]).
- Safety events: cut_ins 1, free_road_stops 1, stops 1 (v12: none).
- Rows whose driving differs from v12's: 41 of 127. Over those rows: 193 merging cars finished their merges -291.9 s in all, our cars spent -273.4 s below 5 m/s before merging, and made their last decisions -140.2 s in all.
- Calls: 195 asked, 20 confirmed, 10 done, 169 declined, 3 ended by the helper, 0 timed out, 13 cancelled, 0 not worth it.
- Who paid, over 20 measured calls: helpers 7.67 s, the cars behind them -0.19 s (8 of them background cars, -0.27 s); hardest braking -3.0 m/s² by a helper and -3.396 m/s² behind one.

**la-sections-01: adams-following-8of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 8 (v12 8), recorded 8 (v12 8).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 8. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: adams-merge-12of16** (8 rows)

- Gates passed: option 1 7 (v12 8; lost rows [18]), approved rule 7 (v12 7; gained rows [16]; lost rows [18]), v15 rules 7 (v12 7; gained rows [16]; lost rows [18]), recorded 7 (v12 7; gained rows [16]; lost rows [18]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 4 of 8. Over those rows: 20 merging cars finished their merges -65.9 s in all, our cars spent -57.8 s below 5 m/s before merging, and made their last decisions -45.3 s in all.
- Calls: 21 asked, 2 confirmed, 2 done, 19 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 2 measured calls: helpers 0.28 s, the cars behind them -0.13 s (2 of them background cars, -0.13 s); hardest braking -3.0 m/s² by a helper and -1.091 m/s² behind one.

**la-sections-01: adams-merge-16of16** (8 rows)

- Gates passed: option 1 8 (v12 7; gained rows [26]), approved rule 6 (v12 5; gained rows [24]), v15 rules 6 (v12 5; gained rows [24]), recorded 6 (v12 5; gained rows [24]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 5 of 8. Over those rows: 24 merging cars finished their merges -43.2 s in all, our cars spent -34.3 s below 5 m/s before merging, and made their last decisions -14.8 s in all.
- Calls: 30 asked, 2 confirmed, 1 done, 27 declined, 0 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 2 measured calls: helpers 0.3 s, the cars behind them 0.04 s (0 of them background cars, 0 s); hardest braking -3.0 m/s² by a helper and -3.396 m/s² behind one.

**la-sections-01: adams-merge-4of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 8 (v12 8), recorded 8 (v12 8).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 8. Over those rows: 9 merging cars finished their merges -9.7 s in all, our cars spent -10.3 s below 5 m/s before merging, and made their last decisions +7.1 s in all.
- Calls: 3 asked, 2 confirmed, 2 done, 1 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 2 measured calls: helpers 2.6 s, the cars behind them -0.67 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -0.719 m/s² behind one.

**la-sections-01: adams-merge-8of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 8 (v12 8), recorded 8 (v12 8).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 8. Over those rows: 12 merging cars finished their merges +0.5 s in all, our cars spent -0.1 s below 5 m/s before merging, and made their last decisions +1.0 s in all.
- Calls: 14 asked, 1 confirmed, 1 done, 12 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.0 s, the cars behind them -0.1 s (1 of them background cars, -0.1 s); hardest braking 0.0 m/s² by a helper and -1.098 m/s² behind one.

**la-sections-01: centre-following-8of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 8 (v12 8), recorded 8 (v12 8).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 8. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: centre-merge-12of16** (8 rows)

- Gates passed: option 1 6 (v12 8; lost rows [96, 98]), approved rule 6 (v12 7; lost rows [98]), v15 rules 6 (v12 7; lost rows [98]), recorded 6 (v12 7; lost rows [98]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 4 of 8. Over those rows: 19 merging cars finished their merges -44.1 s in all, our cars spent -49.1 s below 5 m/s before merging, and made their last decisions -29.5 s in all.
- Calls: 21 asked, 2 confirmed, 2 done, 18 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 2 measured calls: helpers 1.28 s, the cars behind them 0.44 s (1 of them background cars, -0.16 s); hardest braking -1.477 m/s² by a helper and -1.131 m/s² behind one.

**la-sections-01: centre-merge-16of16** (8 rows)

- Gates passed: option 1 7 (v12 7), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 6 of 8. Over those rows: 23 merging cars finished their merges -32.4 s in all, our cars spent -34.6 s below 5 m/s before merging, and made their last decisions -18.1 s in all.
- Calls: 30 asked, 1 confirmed, 0 done, 28 declined, 0 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.01 s, the cars behind them -0.01 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and 0.0 m/s² behind one.

**la-sections-01: centre-merge-4of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 8 (v12 8), recorded 8 (v12 8).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 8. Over those rows: 9 merging cars finished their merges -2.6 s in all, our cars spent -2.8 s below 5 m/s before merging, and made their last decisions +2.0 s in all.
- Calls: 2 asked, 1 confirmed, 1 done, 1 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 1.73 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and None m/s² behind one.

**la-sections-01: centre-merge-8of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 8 (v12 8), recorded 8 (v12 8).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 8. Over those rows: 12 merging cars finished their merges -0.1 s in all, our cars spent -1.9 s below 5 m/s before merging, and made their last decisions +0.8 s in all.
- Calls: 10 asked, 1 confirmed, 1 done, 8 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.02 s, the cars behind them -0.12 s (1 of them background cars, -0.12 s); hardest braking -0.6 m/s² by a helper and -1.098 m/s² behind one.

**la-sections-01: nwloop-following-8of16** (7 rows)

- Gates passed: option 1 7 (v12 7), approved rule 7 (v12 7), v15 rules 7 (v12 7), recorded 7 (v12 7).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 7. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: pasadena-following-8of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 8 (v12 8), recorded 8 (v12 8).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 8. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: pasadena-merge-12of16** (8 rows)

- Gates passed: option 1 4 (v12 5; lost rows [63]), approved rule 4 (v12 5; lost rows [63]), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: free_road_stops 1, stops 1 (v12: none).
- Rows whose driving differs from v12's: 6 of 8. Over those rows: 20 merging cars finished their merges -48.5 s in all, our cars spent -44.4 s below 5 m/s before merging, and made their last decisions -39.4 s in all.
- Calls: 21 asked, 3 confirmed, 0 done, 17 declined, 1 ended by the helper, 0 timed out, 3 cancelled, 0 not worth it.
- Who paid, over 3 measured calls: helpers 0.94 s, the cars behind them 0.22 s (2 of them background cars, 0.23 s); hardest braking -1.0 m/s² by a helper and -0.619 m/s² behind one.

**la-sections-01: pasadena-merge-16of16** (8 rows)

- Gates passed: option 1 6 (v12 5; gained rows [66]), approved rule 6 (v12 5; gained rows [66]), v15 rules 3 (v12 2; gained rows [66]), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 7 of 8. Over those rows: 24 merging cars finished their merges -51.1 s in all, our cars spent -49.4 s below 5 m/s before merging, and made their last decisions -34.0 s in all.
- Calls: 22 asked, 4 confirmed, 0 done, 18 declined, 2 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 4 measured calls: helpers 0.49 s, the cars behind them 0.14 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -0.984 m/s² behind one.

**la-sections-01: pasadena-merge-4of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 6 (v12 6), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 8. Over those rows: 9 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 9 asked, 0 confirmed, 0 done, 9 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: pasadena-merge-8of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 5 (v12 5), recorded 4 (v12 4).
- Safety events: cut_ins 1 (v12: none).
- Rows whose driving differs from v12's: 2 of 8. Over those rows: 12 merging cars finished their merges +5.2 s in all, our cars spent +11.3 s below 5 m/s before merging, and made their last decisions +30.0 s in all.
- Calls: 12 asked, 1 confirmed, 0 done, 11 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.01 s, the cars behind them 0.0 s (1 of them background cars, 0.0 s); hardest braking -1.0 m/s² by a helper and -0.135 m/s² behind one.

## rule:hivemind-v09-ramp

**la-sections-01** (127 rows)

- Gates passed: option 1 41 (v12 119; lost rows [0, 1, 2, 3, 5, 6, 7, 8, 9, 10, 11, 14, 15, 16, 17, 18, 19, 21, 22, 23, 24, 25, 27, 28, 29, 30, 31, 40, 41, 42, 43, 44, 46, 47, 48, 49, 50, 51, 52, 54, 55, 57, 60, 61, 62, 63, 65, 69, 70, 71, 80, 81, 82, 83, 85, 86, 87, 88, 89, 90, 91, 93, 94, 95, 96, 97, 98, 99, 101, 102, 103, 104, 105, 107, 108, 109, 110, 111]), approved rule 41 (v12 113; lost rows [0, 1, 2, 3, 5, 6, 7, 8, 9, 10, 11, 14, 15, 17, 18, 19, 21, 22, 23, 25, 28, 29, 30, 31, 40, 41, 42, 43, 44, 46, 47, 48, 49, 50, 51, 52, 54, 55, 57, 60, 61, 62, 63, 65, 69, 70, 71, 80, 81, 82, 83, 85, 86, 87, 88, 89, 90, 91, 93, 94, 95, 97, 98, 99, 101, 102, 103, 105, 108, 109, 110, 111]), v15 rules 41 (v12 102; lost rows [0, 1, 2, 3, 5, 6, 7, 8, 9, 10, 11, 14, 15, 17, 18, 19, 21, 22, 23, 25, 28, 29, 30, 31, 40, 42, 43, 44, 47, 48, 50, 52, 55, 60, 61, 69, 80, 81, 82, 83, 85, 86, 87, 88, 89, 90, 91, 93, 94, 95, 97, 98, 99, 101, 102, 103, 105, 108, 109, 110, 111]), recorded 34 (v12 100; lost rows [0, 1, 2, 3, 4, 6, 7, 8, 9, 10, 11, 12, 14, 15, 17, 18, 19, 20, 21, 22, 23, 25, 28, 29, 30, 31, 40, 43, 44, 45, 47, 48, 52, 55, 60, 61, 68, 69, 80, 81, 82, 83, 84, 85, 86, 87, 88, 89, 90, 91, 92, 93, 94, 95, 97, 98, 99, 100, 101, 102, 103, 105, 108, 109, 110, 111]).
- Safety events: collisions 1, controlled_emergencies 1, cut_ins 16, emergencies 4, free_road_stops 28, override_episodes 177, stops 36 (v12: none).
- Rows whose driving differs from v12's: 127 of 127. Over those rows: 186 merging cars finished their merges -425.1 s in all, our cars spent +378.3 s below 5 m/s before merging, and made their last decisions +2310.7 s in all.
- Calls: 5 asked, 1 confirmed, 1 done, 4 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 3.72 s, the cars behind them 1.59 s (0 of them background cars, 0 s); hardest braking -3.0 m/s² by a helper and -3.193 m/s² behind one.

**la-sections-01: adams-following-8of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 8 (v12 8), recorded 8 (v12 8).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +8.3 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: adams-merge-12of16** (8 rows)

- Gates passed: option 1 1 (v12 8; lost rows [16, 17, 18, 19, 21, 22, 23]), approved rule 1 (v12 7; lost rows [17, 18, 19, 21, 22, 23]), v15 rules 1 (v12 7; lost rows [17, 18, 19, 21, 22, 23]), recorded 0 (v12 7; lost rows [17, 18, 19, 20, 21, 22, 23]).
- Safety events: free_road_stops 5, override_episodes 26, stops 8 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 18 merging cars finished their merges -77.7 s in all, our cars spent +115.6 s below 5 m/s before merging, and made their last decisions +335.1 s in all.
- Calls: 1 asked, 0 confirmed, 0 done, 1 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: adams-merge-16of16** (8 rows)

- Gates passed: option 1 0 (v12 7; lost rows [24, 25, 27, 28, 29, 30, 31]), approved rule 0 (v12 5; lost rows [25, 28, 29, 30, 31]), v15 rules 0 (v12 5; lost rows [25, 28, 29, 30, 31]), recorded 0 (v12 5; lost rows [25, 28, 29, 30, 31]).
- Safety events: collisions 1, controlled_emergencies 1, emergencies 1, free_road_stops 3, override_episodes 7, stops 3 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 23 merging cars finished their merges -125.9 s in all, our cars spent -97.2 s below 5 m/s before merging, and made their last decisions +45.7 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: adams-merge-4of16** (8 rows)

- Gates passed: option 1 1 (v12 8; lost rows [0, 1, 2, 3, 5, 6, 7]), approved rule 1 (v12 8; lost rows [0, 1, 2, 3, 5, 6, 7]), v15 rules 1 (v12 8; lost rows [0, 1, 2, 3, 5, 6, 7]), recorded 1 (v12 8; lost rows [0, 1, 2, 3, 4, 6, 7]).
- Safety events: cut_ins 3, emergencies 1, free_road_stops 3, override_episodes 30, stops 3 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 9 merging cars finished their merges +29.8 s in all, our cars spent +77.7 s below 5 m/s before merging, and made their last decisions +108.0 s in all.
- Calls: 1 asked, 0 confirmed, 0 done, 1 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: adams-merge-8of16** (8 rows)

- Gates passed: option 1 2 (v12 8; lost rows [8, 9, 10, 11, 14, 15]), approved rule 2 (v12 8; lost rows [8, 9, 10, 11, 14, 15]), v15 rules 2 (v12 8; lost rows [8, 9, 10, 11, 14, 15]), recorded 1 (v12 8; lost rows [8, 9, 10, 11, 12, 14, 15]).
- Safety events: cut_ins 4, override_episodes 12, stops 1 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 12 merging cars finished their merges +42.0 s in all, our cars spent +62.2 s below 5 m/s before merging, and made their last decisions +208.3 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: centre-following-8of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 8 (v12 8), recorded 8 (v12 8).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +11.6 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: centre-merge-12of16** (8 rows)

- Gates passed: option 1 1 (v12 8; lost rows [96, 97, 98, 99, 101, 102, 103]), approved rule 1 (v12 7; lost rows [97, 98, 99, 101, 102, 103]), v15 rules 1 (v12 7; lost rows [97, 98, 99, 101, 102, 103]), recorded 0 (v12 7; lost rows [97, 98, 99, 100, 101, 102, 103]).
- Safety events: emergencies 1, free_road_stops 7, override_episodes 26, stops 9 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 17 merging cars finished their merges -16.9 s in all, our cars spent +165.2 s below 5 m/s before merging, and made their last decisions +322.8 s in all.
- Calls: 1 asked, 0 confirmed, 0 done, 1 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: centre-merge-16of16** (8 rows)

- Gates passed: option 1 0 (v12 7; lost rows [104, 105, 107, 108, 109, 110, 111]), approved rule 0 (v12 5; lost rows [105, 108, 109, 110, 111]), v15 rules 0 (v12 5; lost rows [105, 108, 109, 110, 111]), recorded 0 (v12 5; lost rows [105, 108, 109, 110, 111]).
- Safety events: override_episodes 4 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 23 merging cars finished their merges -129.1 s in all, our cars spent -101.7 s below 5 m/s before merging, and made their last decisions +287.8 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: centre-merge-4of16** (8 rows)

- Gates passed: option 1 1 (v12 8; lost rows [80, 81, 82, 83, 85, 86, 87]), approved rule 1 (v12 8; lost rows [80, 81, 82, 83, 85, 86, 87]), v15 rules 1 (v12 8; lost rows [80, 81, 82, 83, 85, 86, 87]), recorded 0 (v12 8; lost rows [80, 81, 82, 83, 84, 85, 86, 87]).
- Safety events: cut_ins 1, emergencies 1, override_episodes 5 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 9 merging cars finished their merges +33.2 s in all, our cars spent +37.3 s below 5 m/s before merging, and made their last decisions +60.6 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: centre-merge-8of16** (8 rows)

- Gates passed: option 1 1 (v12 8; lost rows [88, 89, 90, 91, 93, 94, 95]), approved rule 1 (v12 8; lost rows [88, 89, 90, 91, 93, 94, 95]), v15 rules 1 (v12 8; lost rows [88, 89, 90, 91, 93, 94, 95]), recorded 0 (v12 8; lost rows [88, 89, 90, 91, 92, 93, 94, 95]).
- Safety events: cut_ins 3, override_episodes 13 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 10 merging cars finished their merges +13.9 s in all, our cars spent +139.8 s below 5 m/s before merging, and made their last decisions +189.3 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: nwloop-following-8of16** (7 rows)

- Gates passed: option 1 7 (v12 7), approved rule 7 (v12 7), v15 rules 7 (v12 7), recorded 7 (v12 7).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 7 of 7. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +4.3 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: pasadena-following-8of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 8 (v12 8), recorded 8 (v12 8).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +8.1 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: pasadena-merge-12of16** (8 rows)

- Gates passed: option 1 0 (v12 5; lost rows [57, 60, 61, 62, 63]), approved rule 0 (v12 5; lost rows [57, 60, 61, 62, 63]), v15 rules 0 (v12 2; lost rows [60, 61]), recorded 0 (v12 2; lost rows [60, 61]).
- Safety events: free_road_stops 4, override_episodes 11, stops 4 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 20 merging cars finished their merges -51.7 s in all, our cars spent +9.1 s below 5 m/s before merging, and made their last decisions +233.5 s in all.
- Calls: 1 asked, 0 confirmed, 0 done, 1 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: pasadena-merge-16of16** (8 rows)

- Gates passed: option 1 1 (v12 5; lost rows [65, 69, 70, 71]), approved rule 1 (v12 5; lost rows [65, 69, 70, 71]), v15 rules 1 (v12 2; lost rows [69]), recorded 0 (v12 2; lost rows [68, 69]).
- Safety events: override_episodes 1 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 24 merging cars finished their merges -148.6 s in all, our cars spent -134.6 s below 5 m/s before merging, and made their last decisions +226.2 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**la-sections-01: pasadena-merge-4of16** (8 rows)

- Gates passed: option 1 1 (v12 8; lost rows [40, 41, 42, 43, 44, 46, 47]), approved rule 1 (v12 8; lost rows [40, 41, 42, 43, 44, 46, 47]), v15 rules 1 (v12 6; lost rows [40, 42, 43, 44, 47]), recorded 0 (v12 5; lost rows [40, 43, 44, 45, 47]).
- Safety events: cut_ins 2, free_road_stops 2, override_episodes 23, stops 4 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 9 merging cars finished their merges +31.8 s in all, our cars spent +71.4 s below 5 m/s before merging, and made their last decisions +109.3 s in all.
- Calls: 1 asked, 1 confirmed, 1 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 3.72 s, the cars behind them 1.59 s (0 of them background cars, 0 s); hardest braking -3.0 m/s² by a helper and -3.193 m/s² behind one.

**la-sections-01: pasadena-merge-8of16** (8 rows)

- Gates passed: option 1 1 (v12 8; lost rows [48, 49, 50, 51, 52, 54, 55]), approved rule 1 (v12 8; lost rows [48, 49, 50, 51, 52, 54, 55]), v15 rules 1 (v12 5; lost rows [48, 50, 52, 55]), recorded 1 (v12 4; lost rows [48, 52, 55]).
- Safety events: cut_ins 3, free_road_stops 4, override_episodes 19, stops 4 (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 12 merging cars finished their merges -25.9 s in all, our cars spent +33.5 s below 5 m/s before merging, and made their last decisions +151.8 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

