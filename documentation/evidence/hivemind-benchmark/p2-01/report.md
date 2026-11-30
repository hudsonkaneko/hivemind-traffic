# Hive-mind benchmark step p2-01 (ledger phase hivemind-2)

Development rows and this track's own rows, SUMO only. Gate counts and movement are side by side. "Against v12" is the same row and seed under expert v12: negative seconds are sooner.

- **Charged:** 169.3 s and 551,359 decisions, 156 episodes on 16 workers (failed).

## rule:expert-v12

**hivemind-p1** (51 rows)

- Gates passed: option 1 47, approved rule 46, v15 rules 45, recorded 45.
- Safety events: none.

**v15-development** (40 rows)

- Gates passed: option 1 36, approved rule 36, v15 rules 35, recorded 34.
- Safety events: cut_ins 2.

**hivemind-p1: A1-adams-16of16** (5 rows)

- Gates passed: option 1 5, approved rule 4, v15 rules 4, recorded 4.
- Safety events: none.

**hivemind-p1: A1-pasadena-16of16** (5 rows)

- Gates passed: option 1 4, approved rule 4, v15 rules 3, recorded 3.
- Safety events: none.

**hivemind-p1: A2-adams-12of16** (5 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 5, recorded 5.
- Safety events: none.

**hivemind-p1: A2-adams-4of16** (5 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 5, recorded 5.
- Safety events: none.

**hivemind-p1: A2-adams-8of16** (5 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 5, recorded 5.
- Safety events: none.

**hivemind-p1: A2-pasadena-12of16** (5 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 5, recorded 5.
- Safety events: none.

**hivemind-p1: A2-pasadena-4of16** (5 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 5, recorded 5.
- Safety events: none.

**hivemind-p1: A2-pasadena-8of16** (5 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 5, recorded 5.
- Safety events: none.

**hivemind-p1: A5-i110-16of16** (5 rows)

- Gates passed: option 1 3, approved rule 3, v15 rules 3, recorded 3.
- Safety events: none.

**hivemind-p1: A5-i110-8of16** (5 rows)

- Gates passed: option 1 4, approved rule 4, v15 rules 4, recorded 4.
- Safety events: none.

**hivemind-p1: C1-pasadena-8of16-loss-10** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: none.

**v15-development: v05-validation-i110-following** (5 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 5, recorded 5.
- Safety events: none.

**v15-development: v05-validation-i110-merge** (5 rows)

- Gates passed: option 1 4, approved rule 4, v15 rules 4, recorded 3.
- Safety events: cut_ins 1.

**v15-development: v12-val-la-nb-pasadena-model-following-8of16-dense** (5 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 5, recorded 5.
- Safety events: none.

**v15-development: v12-val-la-nb-pasadena-model-merge-8of16-medium** (5 rows)

- Gates passed: option 1 3, approved rule 3, v15 rules 3, recorded 3.
- Safety events: none.

**v15-development: v12-val-la-nb-pasadena-model-merge-focused-1of16-medium** (5 rows)

- Gates passed: option 1 4, approved rule 4, v15 rules 3, recorded 3.
- Safety events: none.

**v15-development: v12-val-la-sb-adams-model-merge-8of16-medium** (5 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 5, recorded 5.
- Safety events: cut_ins 1.

**v15-development: v12-val-la-sb-adams-model-merge-focused-1of16-medium** (5 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 5, recorded 5.
- Safety events: none.

**v15-development: v12-val-la-sb-adams-model-passing-4of16-medium** (5 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 5, recorded 5.
- Safety events: none.

## rule:hivemind-v02

**hivemind-p1** (34 rows)

- Gates passed: option 1 29 (v12 30; gained rows [47]; lost rows [6, 44]), approved rule 29 (v12 29; gained rows [7, 47]; lost rows [6, 44]), v15 rules 29 (v12 29; gained rows [7, 47]; lost rows [6, 44]), recorded 29 (v12 29; gained rows [7, 47]; lost rows [6, 44]).
- Safety events: collisions 1, controlled_emergencies 1, emergencies 1 (v12: none).
- Rows whose driving differs from v12's: 20 of 34. Over those rows: 41 merging cars finished their merges -62.8 s in all, our cars spent -49.9 s below 5 m/s before merging, and made their last decisions -332.6 s in all.
- Calls: 112 asked, 28 confirmed, 6 done, 79 declined, 9 ended by the helper, 5 timed out, 13 cancelled, 0 not worth it.
- Who paid, over 27 measured calls: helpers 26.21 s, the cars behind them 4.61 s (4 of them background cars, -0.57 s); hardest braking -4.5 m/s² by a helper and -3.453 m/s² behind one.

**v15-development** (15 rows)

- Gates passed: option 1 11 (v12 12; lost rows [28]), approved rule 11 (v12 12; lost rows [28]), v15 rules 11 (v12 12; lost rows [28]), recorded 10 (v12 11; lost rows [28]).
- Safety events: cut_ins 1, stops 1 (v12: cut_ins 2).
- Rows whose driving differs from v12's: 8 of 15. Over those rows: 21 merging cars finished their merges -64.5 s in all, our cars spent -33.3 s below 5 m/s before merging, and made their last decisions -36.0 s in all.
- Calls: 26 asked, 9 confirmed, 2 done, 17 declined, 2 ended by the helper, 2 timed out, 3 cancelled, 0 not worth it.
- Who paid, over 9 measured calls: helpers 11.15 s, the cars behind them 2.46 s (5 of them background cars, 3.76 s); hardest braking -4.2 m/s² by a helper and -2.22 m/s² behind one.

**hivemind-p1: A1-adams-16of16** (3 rows)

- Gates passed: option 1 2 (v12 3; lost rows [6]), approved rule 2 (v12 2; gained rows [7]; lost rows [6]), v15 rules 2 (v12 2; gained rows [7]; lost rows [6]), recorded 2 (v12 2; gained rows [7]; lost rows [6]).
- Safety events: collisions 1, controlled_emergencies 1, emergencies 1 (v12: none).
- Rows whose driving differs from v12's: 2 of 3. Over those rows: 4 merging cars finished their merges -14.3 s in all, our cars spent -36.4 s below 5 m/s before merging, and made their last decisions -345.2 s in all.
- Calls: 12 asked, 3 confirmed, 0 done, 8 declined, 2 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 2 measured calls: helpers 0.57 s, the cars behind them -0.0 s (0 of them background cars, 0 s); hardest braking -2.5 m/s² by a helper and -1.428 m/s² behind one.

**hivemind-p1: A1-pasadena-16of16** (3 rows)

- Gates passed: option 1 2 (v12 2), approved rule 2 (v12 2), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 3. Over those rows: 5 merging cars finished their merges -12.8 s in all, our cars spent -10.4 s below 5 m/s before merging, and made their last decisions -7.1 s in all.
- Calls: 9 asked, 1 confirmed, 0 done, 7 declined, 1 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.87 s, the cars behind them 0.25 s (0 of them background cars, 0 s); hardest braking -3.7 m/s² by a helper and -3.453 m/s² behind one.

**hivemind-p1: A2-adams-12of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 3. Over those rows: 3 merging cars finished their merges -13.8 s in all, our cars spent -15.1 s below 5 m/s before merging, and made their last decisions -0.3 s in all.
- Calls: 9 asked, 3 confirmed, 1 done, 6 declined, 0 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 3 measured calls: helpers 0.05 s, the cars behind them -0.31 s (1 of them background cars, -0.32 s); hardest braking -1.0 m/s² by a helper and -0.708 m/s² behind one.

**hivemind-p1: A2-adams-4of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 3. Over those rows: 3 merging cars finished their merges +0.9 s in all, our cars spent -0.6 s below 5 m/s before merging, and made their last decisions +0.9 s in all.
- Calls: 7 asked, 2 confirmed, 0 done, 5 declined, 1 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 2 measured calls: helpers -0.09 s, the cars behind them -0.03 s (1 of them background cars, -0.03 s); hardest braking -1.0 m/s² by a helper and -1.229 m/s² behind one.

**hivemind-p1: A2-adams-8of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 3. Over those rows: 3 merging cars finished their merges -13.6 s in all, our cars spent -12.5 s below 5 m/s before merging, and made their last decisions -8.0 s in all.
- Calls: 5 asked, 2 confirmed, 1 done, 3 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 2 measured calls: helpers -0.1 s, the cars behind them -0.5 s (1 of them background cars, -0.24 s); hardest braking -1.0 m/s² by a helper and -0.19 m/s² behind one.

**hivemind-p1: A2-pasadena-12of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 3. Over those rows: 3 merging cars finished their merges -7.3 s in all, our cars spent -7.2 s below 5 m/s before merging, and made their last decisions -26.5 s in all.
- Calls: 9 asked, 1 confirmed, 0 done, 7 declined, 0 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.87 s, the cars behind them 0.25 s (0 of them background cars, 0 s); hardest braking -3.7 m/s² by a helper and -3.453 m/s² behind one.

**hivemind-p1: A2-pasadena-4of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 3. Over those rows: 3 merging cars finished their merges +0.6 s in all, our cars spent +2.2 s below 5 m/s before merging, and made their last decisions +4.1 s in all.
- Calls: 6 asked, 1 confirmed, 0 done, 4 declined, 0 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.71 s, the cars behind them 0.02 s (1 of them background cars, 0.02 s); hardest braking -4.5 m/s² by a helper and -1.229 m/s² behind one.

**hivemind-p1: A2-pasadena-8of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 3. Over those rows: 3 merging cars finished their merges +1.3 s in all, our cars spent +4.9 s below 5 m/s before merging, and made their last decisions +7.2 s in all.
- Calls: 5 asked, 1 confirmed, 0 done, 3 declined, 0 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.71 s, the cars behind them -0.22 s (0 of them background cars, 0 s); hardest braking -4.5 m/s² by a helper and -2.465 m/s² behind one.

**hivemind-p1: A5-i110-16of16** (5 rows)

- Gates passed: option 1 4 (v12 3; gained rows [47]), approved rule 4 (v12 3; gained rows [47]), v15 rules 4 (v12 3; gained rows [47]), recorded 4 (v12 3; gained rows [47]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 5 of 5. Over those rows: 9 merging cars finished their merges +13.4 s in all, our cars spent +25.2 s below 5 m/s before merging, and made their last decisions +40.7 s in all.
- Calls: 31 asked, 10 confirmed, 2 done, 21 declined, 4 ended by the helper, 4 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 10 measured calls: helpers 17.18 s, the cars behind them 4.98 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.216 m/s² behind one.

**hivemind-p1: A5-i110-8of16** (5 rows)

- Gates passed: option 1 3 (v12 4; lost rows [44]), approved rule 3 (v12 4; lost rows [44]), v15 rules 3 (v12 4; lost rows [44]), recorded 3 (v12 4; lost rows [44]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 3 of 5. Over those rows: 5 merging cars finished their merges -17.2 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +1.6 s in all.
- Calls: 19 asked, 4 confirmed, 2 done, 15 declined, 1 ended by the helper, 1 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 4 measured calls: helpers 5.43 s, the cars behind them 0.18 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -0.74 m/s² behind one.

**v15-development: v05-validation-i110-merge** (5 rows)

- Gates passed: option 1 3 (v12 4; lost rows [28]), approved rule 3 (v12 4; lost rows [28]), v15 rules 3 (v12 4; lost rows [28]), recorded 2 (v12 3; lost rows [28]).
- Safety events: cut_ins 1 (v12: cut_ins 1).
- Rows whose driving differs from v12's: 3 of 5. Over those rows: 7 merging cars finished their merges -42.6 s in all, our cars spent -13.2 s below 5 m/s before merging, and made their last decisions -24.3 s in all.
- Calls: 20 asked, 4 confirmed, 1 done, 16 declined, 1 ended by the helper, 2 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 4 measured calls: helpers 5.11 s, the cars behind them 1.79 s (2 of them background cars, 0.79 s); hardest braking -1.0 m/s² by a helper and -0.921 m/s² behind one.

**v15-development: v12-val-la-nb-pasadena-model-merge-8of16-medium** (5 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 5. Over those rows: 7 merging cars finished their merges -12.4 s in all, our cars spent -11.2 s below 5 m/s before merging, and made their last decisions -9.4 s in all.
- Calls: 2 asked, 2 confirmed, 1 done, 0 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 2 measured calls: helpers -0.29 s, the cars behind them -1.63 s (1 of them background cars, -0.01 s); hardest braking -1.0 m/s² by a helper and -1.09 m/s² behind one.

**v15-development: v12-val-la-sb-adams-model-merge-8of16-medium** (5 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: stops 1 (v12: cut_ins 1).
- Rows whose driving differs from v12's: 3 of 5. Over those rows: 7 merging cars finished their merges -9.5 s in all, our cars spent -8.9 s below 5 m/s before merging, and made their last decisions -2.3 s in all.
- Calls: 4 asked, 3 confirmed, 0 done, 1 declined, 1 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 3 measured calls: helpers 6.32 s, the cars behind them 2.3 s (2 of them background cars, 2.99 s); hardest braking -4.2 m/s² by a helper and -2.22 m/s² behind one.

## rule:hivemind-v02-ahead

**hivemind-p1** (10 rows)

- Gates passed: option 1 3 (v12 7; lost rows [41, 44, 45, 46]), approved rule 3 (v12 7; lost rows [41, 44, 45, 46]), v15 rules 3 (v12 7; lost rows [41, 44, 45, 46]), recorded 2 (v12 7; lost rows [41, 44, 45, 46, 49]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 8 of 10. Over those rows: 14 merging cars finished their merges -133.5 s in all, our cars spent -8.9 s below 5 m/s before merging, and made their last decisions -29.8 s in all.
- Calls: 32 asked, 13 confirmed, 8 done, 19 declined, 0 ended by the helper, 5 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 13 measured calls: helpers 23.5 s, the cars behind them 6.9 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.144 m/s² behind one.

**v15-development** (5 rows)

- Gates passed: option 1 1 (v12 4; lost rows [28, 42, 56]), approved rule 1 (v12 4; lost rows [28, 42, 56]), v15 rules 1 (v12 4; lost rows [28, 42, 56]), recorded 0 (v12 3; lost rows [28, 42, 56]).
- Safety events: none (v12: cut_ins 1).
- Rows whose driving differs from v12's: 4 of 5. Over those rows: 7 merging cars finished their merges -78.1 s in all, our cars spent -21.6 s below 5 m/s before merging, and made their last decisions -26.1 s in all.
- Calls: 14 asked, 4 confirmed, 2 done, 10 declined, 0 ended by the helper, 2 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 4 measured calls: helpers 6.33 s, the cars behind them 1.72 s (2 of them background cars, 0.79 s); hardest braking -1.0 m/s² by a helper and -0.972 m/s² behind one.

**hivemind-p1: A5-i110-16of16** (5 rows)

- Gates passed: option 1 1 (v12 3; lost rows [45, 46]), approved rule 1 (v12 3; lost rows [45, 46]), v15 rules 1 (v12 3; lost rows [45, 46]), recorded 0 (v12 3; lost rows [45, 46, 49]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 5 of 5. Over those rows: 9 merging cars finished their merges -100.2 s in all, our cars spent -8.9 s below 5 m/s before merging, and made their last decisions -29.1 s in all.
- Calls: 14 asked, 10 confirmed, 7 done, 4 declined, 0 ended by the helper, 3 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 10 measured calls: helpers 16.46 s, the cars behind them 6.42 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.144 m/s² behind one.

**hivemind-p1: A5-i110-8of16** (5 rows)

- Gates passed: option 1 2 (v12 4; lost rows [41, 44]), approved rule 2 (v12 4; lost rows [41, 44]), v15 rules 2 (v12 4; lost rows [41, 44]), recorded 2 (v12 4; lost rows [41, 44]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 3 of 5. Over those rows: 5 merging cars finished their merges -33.3 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions -0.7 s in all.
- Calls: 18 asked, 3 confirmed, 1 done, 15 declined, 0 ended by the helper, 2 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 3 measured calls: helpers 7.04 s, the cars behind them 0.48 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.003 m/s² behind one.

**v15-development: v05-validation-i110-merge** (5 rows)

- Gates passed: option 1 1 (v12 4; lost rows [28, 42, 56]), approved rule 1 (v12 4; lost rows [28, 42, 56]), v15 rules 1 (v12 4; lost rows [28, 42, 56]), recorded 0 (v12 3; lost rows [28, 42, 56]).
- Safety events: none (v12: cut_ins 1).
- Rows whose driving differs from v12's: 4 of 5. Over those rows: 7 merging cars finished their merges -78.1 s in all, our cars spent -21.6 s below 5 m/s before merging, and made their last decisions -26.1 s in all.
- Calls: 14 asked, 4 confirmed, 2 done, 10 declined, 0 ended by the helper, 2 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 4 measured calls: helpers 6.33 s, the cars behind them 1.72 s (2 of them background cars, 0.79 s); hardest braking -1.0 m/s² by a helper and -0.972 m/s² behind one.

