# Hive-mind benchmark step p3-04 (ledger phase hivemind-3)

Development rows and this track's own rows, SUMO only. Gate counts and movement are side by side. "Against v12" is the same row and seed under expert v12: negative seconds are sooner.

- **Charged:** 639.8 s and 1,377,673 decisions, 422 episodes on 16 workers (complete).

## rule:expert-v12

**hivemind-val** (60 rows)

- Gates passed: option 1 52, approved rule 51, v15 rules 47, recorded 47.
- Safety events: cut_ins 1, emergencies 1, stops 1.

**v15-development** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

**hivemind-val: A1-adams-16of16** (6 rows)

- Gates passed: option 1 6, approved rule 5, v15 rules 5, recorded 5.
- Safety events: none.

**hivemind-val: A1-pasadena-16of16** (6 rows)

- Gates passed: option 1 4, approved rule 4, v15 rules 2, recorded 2.
- Safety events: none.

**hivemind-val: A2-adams-12of16** (6 rows)

- Gates passed: option 1 6, approved rule 6, v15 rules 6, recorded 6.
- Safety events: none.

**hivemind-val: A2-adams-4of16** (6 rows)

- Gates passed: option 1 6, approved rule 6, v15 rules 6, recorded 6.
- Safety events: none.

**hivemind-val: A2-adams-8of16** (6 rows)

- Gates passed: option 1 6, approved rule 6, v15 rules 6, recorded 6.
- Safety events: none.

**hivemind-val: A2-pasadena-12of16** (6 rows)

- Gates passed: option 1 4, approved rule 4, v15 rules 3, recorded 3.
- Safety events: cut_ins 1, emergencies 1.

**hivemind-val: A2-pasadena-4of16** (6 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 5, recorded 5.
- Safety events: none.

**hivemind-val: A2-pasadena-8of16** (6 rows)

- Gates passed: option 1 6, approved rule 6, v15 rules 5, recorded 5.
- Safety events: none.

**hivemind-val: A5-i110-16of16** (6 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 5, recorded 5.
- Safety events: stops 1.

**hivemind-val: A5-i110-8of16** (6 rows)

- Gates passed: option 1 4, approved rule 4, v15 rules 4, recorded 4.
- Safety events: none.

**v15-development: v05-validation-i110-merge** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

## rule:hivemind-pol-g-09506b94f9987004

**hivemind-val** (60 rows)

- Gates passed: option 1 46 (v12 52; gained rows [25]; lost rows [17, 23, 35, 40, 41, 47, 57]), approved rule 46 (v12 51; gained rows [11, 25]; lost rows [17, 23, 35, 40, 41, 47, 57]), v15 rules 42 (v12 47; gained rows [11, 25]; lost rows [17, 23, 35, 40, 41, 47, 57]), recorded 38 (v12 47; gained rows [25]; lost rows [17, 22, 23, 34, 35, 40, 41, 47, 55, 57]).
- Safety events: cut_ins 2, emergencies 3, free_road_stops 12, override_episodes 9, stops 25 (v12: cut_ins 1, emergencies 1, stops 1).
- Rows whose driving differs from v12's: 26 of 60. Over those rows: 115 merging cars finished their merges -149.5 s in all, our cars spent +276.7 s below 5 m/s before merging, and made their last decisions +420.1 s in all.
- Choices: 198 times a car could ask (it asked 198; the rules would have asked 198; 0 differ), and 103 times a car could offer (it offered 81; the rules 81; 0 differ).
- Calls: 198 asked, 28 confirmed, 14 done, 168 declined, 5 ended by the helper, 9 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 26 measured calls: helpers 29.22 s, the cars behind them 4.01 s (4 of them background cars, 3.06 s); hardest braking -1.678 m/s² by a helper and -1.278 m/s² behind one.

**hivemind-val: A1-adams-16of16** (6 rows)

- Gates passed: option 1 6 (v12 6), approved rule 6 (v12 5; gained rows [11]), v15 rules 6 (v12 5; gained rows [11]), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 16 merging cars finished their merges +2.3 s in all, our cars spent +10.7 s below 5 m/s before merging, and made their last decisions +25.9 s in all.
- Choices: 28 times a car could ask (it asked 28; the rules would have asked 28; 0 differ), and 2 times a car could offer (it offered 2; the rules 2; 0 differ).
- Calls: 28 asked, 1 confirmed, 0 done, 26 declined, 1 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A1-pasadena-16of16** (6 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 16 merging cars finished their merges +1.6 s in all, our cars spent -0.3 s below 5 m/s before merging, and made their last decisions +3.8 s in all.
- Choices: 27 times a car could ask (it asked 27; the rules would have asked 27; 0 differ), and 2 times a car could offer (it offered 2; the rules 2; 0 differ).
- Calls: 27 asked, 1 confirmed, 0 done, 26 declined, 1 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.2 s, the cars behind them 0.04 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -0.904 m/s² behind one.

**hivemind-val: A2-adams-12of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [47]), approved rule 5 (v12 6; lost rows [47]), v15 rules 5 (v12 6; lost rows [47]), recorded 5 (v12 6; lost rows [47]).
- Safety events: free_road_stops 3, override_episodes 2, stops 5 (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 12 merging cars finished their merges +37.5 s in all, our cars spent +125.4 s below 5 m/s before merging, and made their last decisions +151.2 s in all.
- Choices: 19 times a car could ask (it asked 19; the rules would have asked 19; 0 differ), and 0 times a car could offer (it offered 0; the rules 0; 0 differ).
- Calls: 19 asked, 0 confirmed, 0 done, 19 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-adams-4of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [35]), approved rule 5 (v12 6; lost rows [35]), v15 rules 5 (v12 6; lost rows [35]), recorded 4 (v12 6; lost rows [34, 35]).
- Safety events: emergencies 1, free_road_stops 4, override_episodes 3, stops 8 (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 8 merging cars finished their merges +27.5 s in all, our cars spent +85.5 s below 5 m/s before merging, and made their last decisions +106.7 s in all.
- Choices: 3 times a car could ask (it asked 3; the rules would have asked 3; 0 differ), and 2 times a car could offer (it offered 2; the rules 2; 0 differ).
- Calls: 3 asked, 1 confirmed, 1 done, 2 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 1.95 s, the cars behind them 0.99 s (1 of them background cars, 0.99 s); hardest braking -1.076 m/s² by a helper and -0.906 m/s² behind one.

**hivemind-val: A2-adams-8of16** (6 rows)

- Gates passed: option 1 4 (v12 6; lost rows [40, 41]), approved rule 4 (v12 6; lost rows [40, 41]), v15 rules 4 (v12 6; lost rows [40, 41]), recorded 4 (v12 6; lost rows [40, 41]).
- Safety events: emergencies 1, free_road_stops 5, override_episodes 4, stops 10 (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 9 merging cars finished their merges +25.9 s in all, our cars spent +128.6 s below 5 m/s before merging, and made their last decisions +156.7 s in all.
- Choices: 9 times a car could ask (it asked 9; the rules would have asked 9; 0 differ), and 2 times a car could offer (it offered 2; the rules 2; 0 differ).
- Calls: 9 asked, 1 confirmed, 1 done, 8 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.81 s, the cars behind them -0.1 s (0 of them background cars, 0 s); hardest braking -1.678 m/s² by a helper and -1.122 m/s² behind one.

**hivemind-val: A2-pasadena-12of16** (6 rows)

- Gates passed: option 1 5 (v12 4; gained rows [25]), approved rule 5 (v12 4; gained rows [25]), v15 rules 4 (v12 3; gained rows [25]), recorded 4 (v12 3; gained rows [25]).
- Safety events: cut_ins 1, emergencies 1 (v12: cut_ins 1, emergencies 1).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 12 merging cars finished their merges -12.7 s in all, our cars spent -0.1 s below 5 m/s before merging, and made their last decisions +5.9 s in all.
- Choices: 16 times a car could ask (it asked 16; the rules would have asked 16; 0 differ), and 1 times a car could offer (it offered 1; the rules 1; 0 differ).
- Calls: 16 asked, 0 confirmed, 0 done, 15 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-pasadena-4of16** (6 rows)

- Gates passed: option 1 4 (v12 5; lost rows [17]), approved rule 4 (v12 5; lost rows [17]), v15 rules 4 (v12 5; lost rows [17]), recorded 4 (v12 5; lost rows [17]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 8 merging cars finished their merges -14.4 s in all, our cars spent -9.3 s below 5 m/s before merging, and made their last decisions +12.8 s in all.
- Choices: 3 times a car could ask (it asked 3; the rules would have asked 3; 0 differ), and 2 times a car could offer (it offered 2; the rules 2; 0 differ).
- Calls: 3 asked, 1 confirmed, 1 done, 2 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 1.78 s, the cars behind them 0.9 s (1 of them background cars, 0.9 s); hardest braking -1.0 m/s² by a helper and -0.926 m/s² behind one.

**hivemind-val: A2-pasadena-8of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [23]), approved rule 5 (v12 6; lost rows [23]), v15 rules 4 (v12 5; lost rows [23]), recorded 3 (v12 5; lost rows [22, 23]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 9 merging cars finished their merges -18.6 s in all, our cars spent -12.9 s below 5 m/s before merging, and made their last decisions +29.2 s in all.
- Choices: 9 times a car could ask (it asked 9; the rules would have asked 9; 0 differ), and 2 times a car could offer (it offered 2; the rules 2; 0 differ).
- Calls: 9 asked, 1 confirmed, 1 done, 8 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.85 s, the cars behind them -0.09 s (0 of them background cars, 0 s); hardest braking -1.045 m/s² by a helper and -0.91 m/s² behind one.

**hivemind-val: A5-i110-16of16** (6 rows)

- Gates passed: option 1 4 (v12 5; lost rows [57]), approved rule 4 (v12 5; lost rows [57]), v15 rules 4 (v12 5; lost rows [57]), recorded 3 (v12 5; lost rows [55, 57]).
- Safety events: stops 2 (v12: stops 1).
- Rows whose driving differs from v12's: 6 of 6. Over those rows: 16 merging cars finished their merges -105.5 s in all, our cars spent -33.1 s below 5 m/s before merging, and made their last decisions -33.8 s in all.
- Choices: 61 times a car could ask (it asked 61; the rules would have asked 61; 0 differ), and 56 times a car could offer (it offered 46; the rules 46; 0 differ).
- Calls: 61 asked, 14 confirmed, 7 done, 47 declined, 1 ended by the helper, 6 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 14 measured calls: helpers 12.76 s, the cars behind them 0.12 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.039 m/s² behind one.

**hivemind-val: A5-i110-8of16** (6 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 4 (v12 4), recorded 4 (v12 4).
- Safety events: cut_ins 1 (v12: none).
- Rows whose driving differs from v12's: 6 of 6. Over those rows: 9 merging cars finished their merges -93.1 s in all, our cars spent -17.8 s below 5 m/s before merging, and made their last decisions -38.3 s in all.
- Choices: 23 times a car could ask (it asked 23; the rules would have asked 23; 0 differ), and 34 times a car could offer (it offered 22; the rules 22; 0 differ).
- Calls: 23 asked, 8 confirmed, 3 done, 15 declined, 2 ended by the helper, 3 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 7 measured calls: helpers 10.86 s, the cars behind them 2.13 s (2 of them background cars, 1.17 s); hardest braking -1.0 m/s² by a helper and -1.278 m/s² behind one.

## rule:hivemind-pol-g-1d7ce4560874b2d6

**hivemind-val** (60 rows)

- Gates passed: option 1 46 (v12 52; gained rows [25]; lost rows [17, 23, 35, 40, 41, 47, 57]), approved rule 46 (v12 51; gained rows [11, 25]; lost rows [17, 23, 35, 40, 41, 47, 57]), v15 rules 42 (v12 47; gained rows [11, 25]; lost rows [17, 23, 35, 40, 41, 47, 57]), recorded 38 (v12 47; gained rows [25]; lost rows [17, 22, 23, 34, 35, 40, 41, 47, 55, 57]).
- Safety events: cut_ins 2, emergencies 3, free_road_stops 12, override_episodes 9, stops 25 (v12: cut_ins 1, emergencies 1, stops 1).
- Rows whose driving differs from v12's: 26 of 60. Over those rows: 115 merging cars finished their merges -149.5 s in all, our cars spent +276.7 s below 5 m/s before merging, and made their last decisions +420.1 s in all.
- Choices: 198 times a car could ask (it asked 198; the rules would have asked 198; 0 differ), and 103 times a car could offer (it offered 81; the rules 81; 0 differ).
- Calls: 198 asked, 28 confirmed, 14 done, 168 declined, 5 ended by the helper, 9 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 26 measured calls: helpers 29.22 s, the cars behind them 4.01 s (4 of them background cars, 3.06 s); hardest braking -1.678 m/s² by a helper and -1.278 m/s² behind one.

**hivemind-val: A1-adams-16of16** (6 rows)

- Gates passed: option 1 6 (v12 6), approved rule 6 (v12 5; gained rows [11]), v15 rules 6 (v12 5; gained rows [11]), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 16 merging cars finished their merges +2.3 s in all, our cars spent +10.7 s below 5 m/s before merging, and made their last decisions +25.9 s in all.
- Choices: 28 times a car could ask (it asked 28; the rules would have asked 28; 0 differ), and 2 times a car could offer (it offered 2; the rules 2; 0 differ).
- Calls: 28 asked, 1 confirmed, 0 done, 26 declined, 1 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A1-pasadena-16of16** (6 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 16 merging cars finished their merges +1.6 s in all, our cars spent -0.3 s below 5 m/s before merging, and made their last decisions +3.8 s in all.
- Choices: 27 times a car could ask (it asked 27; the rules would have asked 27; 0 differ), and 2 times a car could offer (it offered 2; the rules 2; 0 differ).
- Calls: 27 asked, 1 confirmed, 0 done, 26 declined, 1 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.2 s, the cars behind them 0.04 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -0.904 m/s² behind one.

**hivemind-val: A2-adams-12of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [47]), approved rule 5 (v12 6; lost rows [47]), v15 rules 5 (v12 6; lost rows [47]), recorded 5 (v12 6; lost rows [47]).
- Safety events: free_road_stops 3, override_episodes 2, stops 5 (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 12 merging cars finished their merges +37.5 s in all, our cars spent +125.4 s below 5 m/s before merging, and made their last decisions +151.2 s in all.
- Choices: 19 times a car could ask (it asked 19; the rules would have asked 19; 0 differ), and 0 times a car could offer (it offered 0; the rules 0; 0 differ).
- Calls: 19 asked, 0 confirmed, 0 done, 19 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-adams-4of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [35]), approved rule 5 (v12 6; lost rows [35]), v15 rules 5 (v12 6; lost rows [35]), recorded 4 (v12 6; lost rows [34, 35]).
- Safety events: emergencies 1, free_road_stops 4, override_episodes 3, stops 8 (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 8 merging cars finished their merges +27.5 s in all, our cars spent +85.5 s below 5 m/s before merging, and made their last decisions +106.7 s in all.
- Choices: 3 times a car could ask (it asked 3; the rules would have asked 3; 0 differ), and 2 times a car could offer (it offered 2; the rules 2; 0 differ).
- Calls: 3 asked, 1 confirmed, 1 done, 2 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 1.95 s, the cars behind them 0.99 s (1 of them background cars, 0.99 s); hardest braking -1.076 m/s² by a helper and -0.906 m/s² behind one.

**hivemind-val: A2-adams-8of16** (6 rows)

- Gates passed: option 1 4 (v12 6; lost rows [40, 41]), approved rule 4 (v12 6; lost rows [40, 41]), v15 rules 4 (v12 6; lost rows [40, 41]), recorded 4 (v12 6; lost rows [40, 41]).
- Safety events: emergencies 1, free_road_stops 5, override_episodes 4, stops 10 (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 9 merging cars finished their merges +25.9 s in all, our cars spent +128.6 s below 5 m/s before merging, and made their last decisions +156.7 s in all.
- Choices: 9 times a car could ask (it asked 9; the rules would have asked 9; 0 differ), and 2 times a car could offer (it offered 2; the rules 2; 0 differ).
- Calls: 9 asked, 1 confirmed, 1 done, 8 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.81 s, the cars behind them -0.1 s (0 of them background cars, 0 s); hardest braking -1.678 m/s² by a helper and -1.122 m/s² behind one.

**hivemind-val: A2-pasadena-12of16** (6 rows)

- Gates passed: option 1 5 (v12 4; gained rows [25]), approved rule 5 (v12 4; gained rows [25]), v15 rules 4 (v12 3; gained rows [25]), recorded 4 (v12 3; gained rows [25]).
- Safety events: cut_ins 1, emergencies 1 (v12: cut_ins 1, emergencies 1).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 12 merging cars finished their merges -12.7 s in all, our cars spent -0.1 s below 5 m/s before merging, and made their last decisions +5.9 s in all.
- Choices: 16 times a car could ask (it asked 16; the rules would have asked 16; 0 differ), and 1 times a car could offer (it offered 1; the rules 1; 0 differ).
- Calls: 16 asked, 0 confirmed, 0 done, 15 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-pasadena-4of16** (6 rows)

- Gates passed: option 1 4 (v12 5; lost rows [17]), approved rule 4 (v12 5; lost rows [17]), v15 rules 4 (v12 5; lost rows [17]), recorded 4 (v12 5; lost rows [17]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 8 merging cars finished their merges -14.4 s in all, our cars spent -9.3 s below 5 m/s before merging, and made their last decisions +12.8 s in all.
- Choices: 3 times a car could ask (it asked 3; the rules would have asked 3; 0 differ), and 2 times a car could offer (it offered 2; the rules 2; 0 differ).
- Calls: 3 asked, 1 confirmed, 1 done, 2 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 1.78 s, the cars behind them 0.9 s (1 of them background cars, 0.9 s); hardest braking -1.0 m/s² by a helper and -0.926 m/s² behind one.

**hivemind-val: A2-pasadena-8of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [23]), approved rule 5 (v12 6; lost rows [23]), v15 rules 4 (v12 5; lost rows [23]), recorded 3 (v12 5; lost rows [22, 23]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 9 merging cars finished their merges -18.6 s in all, our cars spent -12.9 s below 5 m/s before merging, and made their last decisions +29.2 s in all.
- Choices: 9 times a car could ask (it asked 9; the rules would have asked 9; 0 differ), and 2 times a car could offer (it offered 2; the rules 2; 0 differ).
- Calls: 9 asked, 1 confirmed, 1 done, 8 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.85 s, the cars behind them -0.09 s (0 of them background cars, 0 s); hardest braking -1.045 m/s² by a helper and -0.91 m/s² behind one.

**hivemind-val: A5-i110-16of16** (6 rows)

- Gates passed: option 1 4 (v12 5; lost rows [57]), approved rule 4 (v12 5; lost rows [57]), v15 rules 4 (v12 5; lost rows [57]), recorded 3 (v12 5; lost rows [55, 57]).
- Safety events: stops 2 (v12: stops 1).
- Rows whose driving differs from v12's: 6 of 6. Over those rows: 16 merging cars finished their merges -105.5 s in all, our cars spent -33.1 s below 5 m/s before merging, and made their last decisions -33.8 s in all.
- Choices: 61 times a car could ask (it asked 61; the rules would have asked 61; 0 differ), and 56 times a car could offer (it offered 46; the rules 46; 0 differ).
- Calls: 61 asked, 14 confirmed, 7 done, 47 declined, 1 ended by the helper, 6 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 14 measured calls: helpers 12.76 s, the cars behind them 0.12 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.039 m/s² behind one.

**hivemind-val: A5-i110-8of16** (6 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 4 (v12 4), recorded 4 (v12 4).
- Safety events: cut_ins 1 (v12: none).
- Rows whose driving differs from v12's: 6 of 6. Over those rows: 9 merging cars finished their merges -93.1 s in all, our cars spent -17.8 s below 5 m/s before merging, and made their last decisions -38.3 s in all.
- Choices: 23 times a car could ask (it asked 23; the rules would have asked 23; 0 differ), and 34 times a car could offer (it offered 22; the rules 22; 0 differ).
- Calls: 23 asked, 8 confirmed, 3 done, 15 declined, 2 ended by the helper, 3 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 7 measured calls: helpers 10.86 s, the cars behind them 2.13 s (2 of them background cars, 1.17 s); hardest braking -1.0 m/s² by a helper and -1.278 m/s² behind one.

## rule:hivemind-pol-g-e3a37b0b3097c7ff

**hivemind-val** (60 rows)

- Gates passed: option 1 47 (v12 52; gained rows [25]; lost rows [17, 23, 35, 41, 47, 57]), approved rule 47 (v12 51; gained rows [11, 25]; lost rows [17, 23, 35, 41, 47, 57]), v15 rules 43 (v12 47; gained rows [11, 25]; lost rows [17, 23, 35, 41, 47, 57]), recorded 41 (v12 47; gained rows [25]; lost rows [17, 23, 35, 41, 47, 55, 57]).
- Safety events: cut_ins 2, emergencies 3, free_road_stops 12, override_episodes 9, stops 25 (v12: cut_ins 1, emergencies 1, stops 1).
- Rows whose driving differs from v12's: 22 of 60. Over those rows: 115 merging cars finished their merges -120.0 s in all, our cars spent +307.6 s below 5 m/s before merging, and made their last decisions +414.7 s in all.
- Choices: 210 times a car could ask (it asked 210; the rules would have asked 210; 0 differ), and 103 times a car could offer (it offered 73; the rules 81; 8 differ).
- Calls: 210 asked, 24 confirmed, 10 done, 184 declined, 5 ended by the helper, 9 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 22 measured calls: helpers 23.81 s, the cars behind them 2.3 s (2 of them background cars, 1.17 s); hardest braking -1.0 m/s² by a helper and -1.278 m/s² behind one.

**hivemind-val: A1-adams-16of16** (6 rows)

- Gates passed: option 1 6 (v12 6), approved rule 6 (v12 5; gained rows [11]), v15 rules 6 (v12 5; gained rows [11]), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 16 merging cars finished their merges +2.3 s in all, our cars spent +10.7 s below 5 m/s before merging, and made their last decisions +25.9 s in all.
- Choices: 28 times a car could ask (it asked 28; the rules would have asked 28; 0 differ), and 2 times a car could offer (it offered 2; the rules 2; 0 differ).
- Calls: 28 asked, 1 confirmed, 0 done, 26 declined, 1 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A1-pasadena-16of16** (6 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 16 merging cars finished their merges +1.6 s in all, our cars spent -0.3 s below 5 m/s before merging, and made their last decisions +3.8 s in all.
- Choices: 27 times a car could ask (it asked 27; the rules would have asked 27; 0 differ), and 2 times a car could offer (it offered 2; the rules 2; 0 differ).
- Calls: 27 asked, 1 confirmed, 0 done, 26 declined, 1 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.2 s, the cars behind them 0.04 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -0.904 m/s² behind one.

**hivemind-val: A2-adams-12of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [47]), approved rule 5 (v12 6; lost rows [47]), v15 rules 5 (v12 6; lost rows [47]), recorded 5 (v12 6; lost rows [47]).
- Safety events: free_road_stops 3, override_episodes 2, stops 5 (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 12 merging cars finished their merges +37.5 s in all, our cars spent +125.4 s below 5 m/s before merging, and made their last decisions +151.2 s in all.
- Choices: 19 times a car could ask (it asked 19; the rules would have asked 19; 0 differ), and 0 times a car could offer (it offered 0; the rules 0; 0 differ).
- Calls: 19 asked, 0 confirmed, 0 done, 19 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-adams-4of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [35]), approved rule 5 (v12 6; lost rows [35]), v15 rules 5 (v12 6; lost rows [35]), recorded 5 (v12 6; lost rows [35]).
- Safety events: emergencies 1, free_road_stops 4, override_episodes 3, stops 8 (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 8 merging cars finished their merges +32.3 s in all, our cars spent +90.4 s below 5 m/s before merging, and made their last decisions +104.6 s in all.
- Choices: 6 times a car could ask (it asked 6; the rules would have asked 6; 0 differ), and 2 times a car could offer (it offered 0; the rules 2; 2 differ).
- Calls: 6 asked, 0 confirmed, 0 done, 6 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-adams-8of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [41]), approved rule 5 (v12 6; lost rows [41]), v15 rules 5 (v12 6; lost rows [41]), recorded 5 (v12 6; lost rows [41]).
- Safety events: emergencies 1, free_road_stops 5, override_episodes 4, stops 10 (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 9 merging cars finished their merges +35.7 s in all, our cars spent +138.9 s below 5 m/s before merging, and made their last decisions +154.3 s in all.
- Choices: 12 times a car could ask (it asked 12; the rules would have asked 12; 0 differ), and 2 times a car could offer (it offered 0; the rules 2; 2 differ).
- Calls: 12 asked, 0 confirmed, 0 done, 12 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-pasadena-12of16** (6 rows)

- Gates passed: option 1 5 (v12 4; gained rows [25]), approved rule 5 (v12 4; gained rows [25]), v15 rules 4 (v12 3; gained rows [25]), recorded 4 (v12 3; gained rows [25]).
- Safety events: cut_ins 1, emergencies 1 (v12: cut_ins 1, emergencies 1).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 12 merging cars finished their merges -12.7 s in all, our cars spent -0.1 s below 5 m/s before merging, and made their last decisions +5.9 s in all.
- Choices: 16 times a car could ask (it asked 16; the rules would have asked 16; 0 differ), and 1 times a car could offer (it offered 1; the rules 1; 0 differ).
- Calls: 16 asked, 0 confirmed, 0 done, 15 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-pasadena-4of16** (6 rows)

- Gates passed: option 1 4 (v12 5; lost rows [17]), approved rule 4 (v12 5; lost rows [17]), v15 rules 4 (v12 5; lost rows [17]), recorded 4 (v12 5; lost rows [17]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 8 merging cars finished their merges -9.2 s in all, our cars spent -3.8 s below 5 m/s before merging, and made their last decisions +11.8 s in all.
- Choices: 6 times a car could ask (it asked 6; the rules would have asked 6; 0 differ), and 2 times a car could offer (it offered 0; the rules 2; 2 differ).
- Calls: 6 asked, 0 confirmed, 0 done, 6 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-pasadena-8of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [23]), approved rule 5 (v12 6; lost rows [23]), v15 rules 4 (v12 5; lost rows [23]), recorded 4 (v12 5; lost rows [23]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 9 merging cars finished their merges -8.9 s in all, our cars spent -2.7 s below 5 m/s before merging, and made their last decisions +29.3 s in all.
- Choices: 12 times a car could ask (it asked 12; the rules would have asked 12; 0 differ), and 2 times a car could offer (it offered 0; the rules 2; 2 differ).
- Calls: 12 asked, 0 confirmed, 0 done, 12 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A5-i110-16of16** (6 rows)

- Gates passed: option 1 4 (v12 5; lost rows [57]), approved rule 4 (v12 5; lost rows [57]), v15 rules 4 (v12 5; lost rows [57]), recorded 3 (v12 5; lost rows [55, 57]).
- Safety events: stops 2 (v12: stops 1).
- Rows whose driving differs from v12's: 6 of 6. Over those rows: 16 merging cars finished their merges -105.5 s in all, our cars spent -33.1 s below 5 m/s before merging, and made their last decisions -33.8 s in all.
- Choices: 61 times a car could ask (it asked 61; the rules would have asked 61; 0 differ), and 56 times a car could offer (it offered 46; the rules 46; 0 differ).
- Calls: 61 asked, 14 confirmed, 7 done, 47 declined, 1 ended by the helper, 6 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 14 measured calls: helpers 12.76 s, the cars behind them 0.12 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.039 m/s² behind one.

**hivemind-val: A5-i110-8of16** (6 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 4 (v12 4), recorded 4 (v12 4).
- Safety events: cut_ins 1 (v12: none).
- Rows whose driving differs from v12's: 6 of 6. Over those rows: 9 merging cars finished their merges -93.1 s in all, our cars spent -17.8 s below 5 m/s before merging, and made their last decisions -38.3 s in all.
- Choices: 23 times a car could ask (it asked 23; the rules would have asked 23; 0 differ), and 34 times a car could offer (it offered 22; the rules 22; 0 differ).
- Calls: 23 asked, 8 confirmed, 3 done, 15 declined, 2 ended by the helper, 3 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 7 measured calls: helpers 10.86 s, the cars behind them 2.13 s (2 of them background cars, 1.17 s); hardest braking -1.0 m/s² by a helper and -1.278 m/s² behind one.

## rule:hivemind-pol-g-ff2b3ff2e956d882

**hivemind-val** (60 rows)

- Gates passed: option 1 46 (v12 52; gained rows [25]; lost rows [17, 23, 35, 40, 41, 47, 57]), approved rule 46 (v12 51; gained rows [11, 25]; lost rows [17, 23, 35, 40, 41, 47, 57]), v15 rules 42 (v12 47; gained rows [11, 25]; lost rows [17, 23, 35, 40, 41, 47, 57]), recorded 38 (v12 47; gained rows [25]; lost rows [17, 22, 23, 34, 35, 40, 41, 47, 55, 57]).
- Safety events: cut_ins 2, emergencies 3, free_road_stops 12, override_episodes 9, stops 25 (v12: cut_ins 1, emergencies 1, stops 1).
- Rows whose driving differs from v12's: 26 of 60. Over those rows: 115 merging cars finished their merges -149.5 s in all, our cars spent +276.7 s below 5 m/s before merging, and made their last decisions +420.1 s in all.
- Choices: 198 times a car could ask (it asked 198; the rules would have asked 198; 0 differ), and 103 times a car could offer (it offered 81; the rules 81; 0 differ).
- Calls: 198 asked, 28 confirmed, 14 done, 168 declined, 5 ended by the helper, 9 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 26 measured calls: helpers 29.22 s, the cars behind them 4.01 s (4 of them background cars, 3.06 s); hardest braking -1.678 m/s² by a helper and -1.278 m/s² behind one.

**hivemind-val: A1-adams-16of16** (6 rows)

- Gates passed: option 1 6 (v12 6), approved rule 6 (v12 5; gained rows [11]), v15 rules 6 (v12 5; gained rows [11]), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 16 merging cars finished their merges +2.3 s in all, our cars spent +10.7 s below 5 m/s before merging, and made their last decisions +25.9 s in all.
- Choices: 28 times a car could ask (it asked 28; the rules would have asked 28; 0 differ), and 2 times a car could offer (it offered 2; the rules 2; 0 differ).
- Calls: 28 asked, 1 confirmed, 0 done, 26 declined, 1 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A1-pasadena-16of16** (6 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 16 merging cars finished their merges +1.6 s in all, our cars spent -0.3 s below 5 m/s before merging, and made their last decisions +3.8 s in all.
- Choices: 27 times a car could ask (it asked 27; the rules would have asked 27; 0 differ), and 2 times a car could offer (it offered 2; the rules 2; 0 differ).
- Calls: 27 asked, 1 confirmed, 0 done, 26 declined, 1 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.2 s, the cars behind them 0.04 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -0.904 m/s² behind one.

**hivemind-val: A2-adams-12of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [47]), approved rule 5 (v12 6; lost rows [47]), v15 rules 5 (v12 6; lost rows [47]), recorded 5 (v12 6; lost rows [47]).
- Safety events: free_road_stops 3, override_episodes 2, stops 5 (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 12 merging cars finished their merges +37.5 s in all, our cars spent +125.4 s below 5 m/s before merging, and made their last decisions +151.2 s in all.
- Choices: 19 times a car could ask (it asked 19; the rules would have asked 19; 0 differ), and 0 times a car could offer (it offered 0; the rules 0; 0 differ).
- Calls: 19 asked, 0 confirmed, 0 done, 19 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-adams-4of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [35]), approved rule 5 (v12 6; lost rows [35]), v15 rules 5 (v12 6; lost rows [35]), recorded 4 (v12 6; lost rows [34, 35]).
- Safety events: emergencies 1, free_road_stops 4, override_episodes 3, stops 8 (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 8 merging cars finished their merges +27.5 s in all, our cars spent +85.5 s below 5 m/s before merging, and made their last decisions +106.7 s in all.
- Choices: 3 times a car could ask (it asked 3; the rules would have asked 3; 0 differ), and 2 times a car could offer (it offered 2; the rules 2; 0 differ).
- Calls: 3 asked, 1 confirmed, 1 done, 2 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 1.95 s, the cars behind them 0.99 s (1 of them background cars, 0.99 s); hardest braking -1.076 m/s² by a helper and -0.906 m/s² behind one.

**hivemind-val: A2-adams-8of16** (6 rows)

- Gates passed: option 1 4 (v12 6; lost rows [40, 41]), approved rule 4 (v12 6; lost rows [40, 41]), v15 rules 4 (v12 6; lost rows [40, 41]), recorded 4 (v12 6; lost rows [40, 41]).
- Safety events: emergencies 1, free_road_stops 5, override_episodes 4, stops 10 (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 9 merging cars finished their merges +25.9 s in all, our cars spent +128.6 s below 5 m/s before merging, and made their last decisions +156.7 s in all.
- Choices: 9 times a car could ask (it asked 9; the rules would have asked 9; 0 differ), and 2 times a car could offer (it offered 2; the rules 2; 0 differ).
- Calls: 9 asked, 1 confirmed, 1 done, 8 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.81 s, the cars behind them -0.1 s (0 of them background cars, 0 s); hardest braking -1.678 m/s² by a helper and -1.122 m/s² behind one.

**hivemind-val: A2-pasadena-12of16** (6 rows)

- Gates passed: option 1 5 (v12 4; gained rows [25]), approved rule 5 (v12 4; gained rows [25]), v15 rules 4 (v12 3; gained rows [25]), recorded 4 (v12 3; gained rows [25]).
- Safety events: cut_ins 1, emergencies 1 (v12: cut_ins 1, emergencies 1).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 12 merging cars finished their merges -12.7 s in all, our cars spent -0.1 s below 5 m/s before merging, and made their last decisions +5.9 s in all.
- Choices: 16 times a car could ask (it asked 16; the rules would have asked 16; 0 differ), and 1 times a car could offer (it offered 1; the rules 1; 0 differ).
- Calls: 16 asked, 0 confirmed, 0 done, 15 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-pasadena-4of16** (6 rows)

- Gates passed: option 1 4 (v12 5; lost rows [17]), approved rule 4 (v12 5; lost rows [17]), v15 rules 4 (v12 5; lost rows [17]), recorded 4 (v12 5; lost rows [17]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 8 merging cars finished their merges -14.4 s in all, our cars spent -9.3 s below 5 m/s before merging, and made their last decisions +12.8 s in all.
- Choices: 3 times a car could ask (it asked 3; the rules would have asked 3; 0 differ), and 2 times a car could offer (it offered 2; the rules 2; 0 differ).
- Calls: 3 asked, 1 confirmed, 1 done, 2 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 1.78 s, the cars behind them 0.9 s (1 of them background cars, 0.9 s); hardest braking -1.0 m/s² by a helper and -0.926 m/s² behind one.

**hivemind-val: A2-pasadena-8of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [23]), approved rule 5 (v12 6; lost rows [23]), v15 rules 4 (v12 5; lost rows [23]), recorded 3 (v12 5; lost rows [22, 23]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 9 merging cars finished their merges -18.6 s in all, our cars spent -12.9 s below 5 m/s before merging, and made their last decisions +29.2 s in all.
- Choices: 9 times a car could ask (it asked 9; the rules would have asked 9; 0 differ), and 2 times a car could offer (it offered 2; the rules 2; 0 differ).
- Calls: 9 asked, 1 confirmed, 1 done, 8 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.85 s, the cars behind them -0.09 s (0 of them background cars, 0 s); hardest braking -1.045 m/s² by a helper and -0.91 m/s² behind one.

**hivemind-val: A5-i110-16of16** (6 rows)

- Gates passed: option 1 4 (v12 5; lost rows [57]), approved rule 4 (v12 5; lost rows [57]), v15 rules 4 (v12 5; lost rows [57]), recorded 3 (v12 5; lost rows [55, 57]).
- Safety events: stops 2 (v12: stops 1).
- Rows whose driving differs from v12's: 6 of 6. Over those rows: 16 merging cars finished their merges -105.5 s in all, our cars spent -33.1 s below 5 m/s before merging, and made their last decisions -33.8 s in all.
- Choices: 61 times a car could ask (it asked 61; the rules would have asked 61; 0 differ), and 56 times a car could offer (it offered 46; the rules 46; 0 differ).
- Calls: 61 asked, 14 confirmed, 7 done, 47 declined, 1 ended by the helper, 6 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 14 measured calls: helpers 12.76 s, the cars behind them 0.12 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.039 m/s² behind one.

**hivemind-val: A5-i110-8of16** (6 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 4 (v12 4), recorded 4 (v12 4).
- Safety events: cut_ins 1 (v12: none).
- Rows whose driving differs from v12's: 6 of 6. Over those rows: 9 merging cars finished their merges -93.1 s in all, our cars spent -17.8 s below 5 m/s before merging, and made their last decisions -38.3 s in all.
- Choices: 23 times a car could ask (it asked 23; the rules would have asked 23; 0 differ), and 34 times a car could offer (it offered 22; the rules 22; 0 differ).
- Calls: 23 asked, 8 confirmed, 3 done, 15 declined, 2 ended by the helper, 3 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 7 measured calls: helpers 10.86 s, the cars behind them 2.13 s (2 of them background cars, 1.17 s); hardest braking -1.0 m/s² by a helper and -1.278 m/s² behind one.

## rule:hivemind-v04

**hivemind-val** (60 rows)

- Gates passed: option 1 46 (v12 52; gained rows [25]; lost rows [17, 23, 35, 40, 41, 47, 57]), approved rule 46 (v12 51; gained rows [11, 25]; lost rows [17, 23, 35, 40, 41, 47, 57]), v15 rules 42 (v12 47; gained rows [11, 25]; lost rows [17, 23, 35, 40, 41, 47, 57]), recorded 38 (v12 47; gained rows [25]; lost rows [17, 22, 23, 34, 35, 40, 41, 47, 55, 57]).
- Safety events: cut_ins 2, emergencies 3, free_road_stops 12, override_episodes 9, stops 25 (v12: cut_ins 1, emergencies 1, stops 1).
- Rows whose driving differs from v12's: 26 of 60. Over those rows: 115 merging cars finished their merges -149.5 s in all, our cars spent +276.7 s below 5 m/s before merging, and made their last decisions +420.1 s in all.
- Calls: 198 asked, 28 confirmed, 14 done, 168 declined, 5 ended by the helper, 9 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 26 measured calls: helpers 29.22 s, the cars behind them 4.01 s (4 of them background cars, 3.06 s); hardest braking -1.678 m/s² by a helper and -1.278 m/s² behind one.

**hivemind-val: A1-adams-16of16** (6 rows)

- Gates passed: option 1 6 (v12 6), approved rule 6 (v12 5; gained rows [11]), v15 rules 6 (v12 5; gained rows [11]), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 16 merging cars finished their merges +2.3 s in all, our cars spent +10.7 s below 5 m/s before merging, and made their last decisions +25.9 s in all.
- Calls: 28 asked, 1 confirmed, 0 done, 26 declined, 1 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A1-pasadena-16of16** (6 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 16 merging cars finished their merges +1.6 s in all, our cars spent -0.3 s below 5 m/s before merging, and made their last decisions +3.8 s in all.
- Calls: 27 asked, 1 confirmed, 0 done, 26 declined, 1 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.2 s, the cars behind them 0.04 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -0.904 m/s² behind one.

**hivemind-val: A2-adams-12of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [47]), approved rule 5 (v12 6; lost rows [47]), v15 rules 5 (v12 6; lost rows [47]), recorded 5 (v12 6; lost rows [47]).
- Safety events: free_road_stops 3, override_episodes 2, stops 5 (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 12 merging cars finished their merges +37.5 s in all, our cars spent +125.4 s below 5 m/s before merging, and made their last decisions +151.2 s in all.
- Calls: 19 asked, 0 confirmed, 0 done, 19 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-adams-4of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [35]), approved rule 5 (v12 6; lost rows [35]), v15 rules 5 (v12 6; lost rows [35]), recorded 4 (v12 6; lost rows [34, 35]).
- Safety events: emergencies 1, free_road_stops 4, override_episodes 3, stops 8 (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 8 merging cars finished their merges +27.5 s in all, our cars spent +85.5 s below 5 m/s before merging, and made their last decisions +106.7 s in all.
- Calls: 3 asked, 1 confirmed, 1 done, 2 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 1.95 s, the cars behind them 0.99 s (1 of them background cars, 0.99 s); hardest braking -1.076 m/s² by a helper and -0.906 m/s² behind one.

**hivemind-val: A2-adams-8of16** (6 rows)

- Gates passed: option 1 4 (v12 6; lost rows [40, 41]), approved rule 4 (v12 6; lost rows [40, 41]), v15 rules 4 (v12 6; lost rows [40, 41]), recorded 4 (v12 6; lost rows [40, 41]).
- Safety events: emergencies 1, free_road_stops 5, override_episodes 4, stops 10 (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 9 merging cars finished their merges +25.9 s in all, our cars spent +128.6 s below 5 m/s before merging, and made their last decisions +156.7 s in all.
- Calls: 9 asked, 1 confirmed, 1 done, 8 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.81 s, the cars behind them -0.1 s (0 of them background cars, 0 s); hardest braking -1.678 m/s² by a helper and -1.122 m/s² behind one.

**hivemind-val: A2-pasadena-12of16** (6 rows)

- Gates passed: option 1 5 (v12 4; gained rows [25]), approved rule 5 (v12 4; gained rows [25]), v15 rules 4 (v12 3; gained rows [25]), recorded 4 (v12 3; gained rows [25]).
- Safety events: cut_ins 1, emergencies 1 (v12: cut_ins 1, emergencies 1).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 12 merging cars finished their merges -12.7 s in all, our cars spent -0.1 s below 5 m/s before merging, and made their last decisions +5.9 s in all.
- Calls: 16 asked, 0 confirmed, 0 done, 15 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-pasadena-4of16** (6 rows)

- Gates passed: option 1 4 (v12 5; lost rows [17]), approved rule 4 (v12 5; lost rows [17]), v15 rules 4 (v12 5; lost rows [17]), recorded 4 (v12 5; lost rows [17]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 8 merging cars finished their merges -14.4 s in all, our cars spent -9.3 s below 5 m/s before merging, and made their last decisions +12.8 s in all.
- Calls: 3 asked, 1 confirmed, 1 done, 2 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 1.78 s, the cars behind them 0.9 s (1 of them background cars, 0.9 s); hardest braking -1.0 m/s² by a helper and -0.926 m/s² behind one.

**hivemind-val: A2-pasadena-8of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [23]), approved rule 5 (v12 6; lost rows [23]), v15 rules 4 (v12 5; lost rows [23]), recorded 3 (v12 5; lost rows [22, 23]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 9 merging cars finished their merges -18.6 s in all, our cars spent -12.9 s below 5 m/s before merging, and made their last decisions +29.2 s in all.
- Calls: 9 asked, 1 confirmed, 1 done, 8 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.85 s, the cars behind them -0.09 s (0 of them background cars, 0 s); hardest braking -1.045 m/s² by a helper and -0.91 m/s² behind one.

**hivemind-val: A5-i110-16of16** (6 rows)

- Gates passed: option 1 4 (v12 5; lost rows [57]), approved rule 4 (v12 5; lost rows [57]), v15 rules 4 (v12 5; lost rows [57]), recorded 3 (v12 5; lost rows [55, 57]).
- Safety events: stops 2 (v12: stops 1).
- Rows whose driving differs from v12's: 6 of 6. Over those rows: 16 merging cars finished their merges -105.5 s in all, our cars spent -33.1 s below 5 m/s before merging, and made their last decisions -33.8 s in all.
- Calls: 61 asked, 14 confirmed, 7 done, 47 declined, 1 ended by the helper, 6 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 14 measured calls: helpers 12.76 s, the cars behind them 0.12 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.039 m/s² behind one.

**hivemind-val: A5-i110-8of16** (6 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 4 (v12 4), recorded 4 (v12 4).
- Safety events: cut_ins 1 (v12: none).
- Rows whose driving differs from v12's: 6 of 6. Over those rows: 9 merging cars finished their merges -93.1 s in all, our cars spent -17.8 s below 5 m/s before merging, and made their last decisions -38.3 s in all.
- Calls: 23 asked, 8 confirmed, 3 done, 15 declined, 2 ended by the helper, 3 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 7 measured calls: helpers 10.86 s, the cars behind them 2.13 s (2 of them background cars, 1.17 s); hardest braking -1.0 m/s² by a helper and -1.278 m/s² behind one.

## rule:hivemind-v04-notice

**hivemind-val** (60 rows)

- Gates passed: option 1 48 (v12 52; gained rows [25]; lost rows [17, 23, 35, 41, 47]), approved rule 48 (v12 51; gained rows [11, 25]; lost rows [17, 23, 35, 41, 47]), v15 rules 44 (v12 47; gained rows [11, 25]; lost rows [17, 23, 35, 41, 47]), recorded 43 (v12 47; gained rows [25]; lost rows [17, 23, 35, 41, 47]).
- Safety events: cut_ins 1, emergencies 3, free_road_stops 12, override_episodes 9, stops 24 (v12: cut_ins 1, emergencies 1, stops 1).
- Rows whose driving differs from v12's: 10 of 60. Over those rows: 115 merging cars finished their merges +77.4 s in all, our cars spent +358.5 s below 5 m/s before merging, and made their last decisions +484.1 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A1-adams-16of16** (6 rows)

- Gates passed: option 1 6 (v12 6), approved rule 6 (v12 5; gained rows [11]), v15 rules 6 (v12 5; gained rows [11]), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 16 merging cars finished their merges +2.3 s in all, our cars spent +10.7 s below 5 m/s before merging, and made their last decisions +25.9 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A1-pasadena-16of16** (6 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 16 merging cars finished their merges +0.4 s in all, our cars spent -0.3 s below 5 m/s before merging, and made their last decisions +1.1 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-adams-12of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [47]), approved rule 5 (v12 6; lost rows [47]), v15 rules 5 (v12 6; lost rows [47]), recorded 5 (v12 6; lost rows [47]).
- Safety events: free_road_stops 3, override_episodes 2, stops 5 (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 12 merging cars finished their merges +37.5 s in all, our cars spent +125.4 s below 5 m/s before merging, and made their last decisions +151.2 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-adams-4of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [35]), approved rule 5 (v12 6; lost rows [35]), v15 rules 5 (v12 6; lost rows [35]), recorded 5 (v12 6; lost rows [35]).
- Safety events: emergencies 1, free_road_stops 4, override_episodes 3, stops 8 (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 8 merging cars finished their merges +32.3 s in all, our cars spent +90.4 s below 5 m/s before merging, and made their last decisions +104.6 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-adams-8of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [41]), approved rule 5 (v12 6; lost rows [41]), v15 rules 5 (v12 6; lost rows [41]), recorded 5 (v12 6; lost rows [41]).
- Safety events: emergencies 1, free_road_stops 5, override_episodes 4, stops 10 (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 9 merging cars finished their merges +35.7 s in all, our cars spent +138.9 s below 5 m/s before merging, and made their last decisions +154.3 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-pasadena-12of16** (6 rows)

- Gates passed: option 1 5 (v12 4; gained rows [25]), approved rule 5 (v12 4; gained rows [25]), v15 rules 4 (v12 3; gained rows [25]), recorded 4 (v12 3; gained rows [25]).
- Safety events: cut_ins 1, emergencies 1 (v12: cut_ins 1, emergencies 1).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 12 merging cars finished their merges -12.7 s in all, our cars spent -0.1 s below 5 m/s before merging, and made their last decisions +5.9 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-pasadena-4of16** (6 rows)

- Gates passed: option 1 4 (v12 5; lost rows [17]), approved rule 4 (v12 5; lost rows [17]), v15 rules 4 (v12 5; lost rows [17]), recorded 4 (v12 5; lost rows [17]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 8 merging cars finished their merges -9.2 s in all, our cars spent -3.8 s below 5 m/s before merging, and made their last decisions +11.8 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-pasadena-8of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [23]), approved rule 5 (v12 6; lost rows [23]), v15 rules 4 (v12 5; lost rows [23]), recorded 4 (v12 5; lost rows [23]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 9 merging cars finished their merges -8.9 s in all, our cars spent -2.7 s below 5 m/s before merging, and made their last decisions +29.3 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A5-i110-16of16** (6 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: stops 1 (v12: stops 1).
- Rows whose driving differs from v12's: 0 of 6. Over those rows: 16 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A5-i110-8of16** (6 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 4 (v12 4), recorded 4 (v12 4).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 6. Over those rows: 9 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

