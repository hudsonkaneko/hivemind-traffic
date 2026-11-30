# Hive-mind benchmark step p2-06 (ledger phase hivemind-2)

Development rows and this track's own rows, SUMO only. Gate counts and movement are side by side. "Against v12" is the same row and seed under expert v12: negative seconds are sooner.

- **Charged:** 250.8 s and 540,212 decisions, 171 episodes on 16 workers (complete).

## rule:expert-v12

**v15-development** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

**v15-development: v05-validation-i110-merge** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

## rule:hivemind-v05

**hivemind-p1** (34 rows)

- Gates passed: option 1 29 (v12 30; lost rows [44]), approved rule 29 (v12 29; gained rows [7]; lost rows [44]), v15 rules 29 (v12 29; gained rows [7]; lost rows [44]), recorded 29 (v12 29; gained rows [7]; lost rows [44]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 15 of 34. Over those rows: 42 merging cars finished their merges -84.8 s in all, our cars spent -31.5 s below 5 m/s before merging, and made their last decisions +11.2 s in all.
- Calls: 94 asked, 20 confirmed, 8 done, 69 declined, 3 ended by the helper, 8 timed out, 6 cancelled, 0 not worth it.
- Who paid, over 20 measured calls: helpers 19.59 s, the cars behind them 2.82 s (2 of them background cars, -0.48 s); hardest braking -1.0 m/s² by a helper and -1.0 m/s² behind one.

**hivemind-val** (60 rows)

- Gates passed: option 1 51 (v12 52; gained rows [25]; lost rows [40, 57]), approved rule 51 (v12 51; gained rows [11, 25]; lost rows [40, 57]), v15 rules 47 (v12 47; gained rows [11, 25]; lost rows [40, 57]), recorded 44 (v12 47; gained rows [11, 25]; lost rows [22, 34, 40, 55, 57]).
- Safety events: cut_ins 2, emergencies 1, stops 2 (v12: cut_ins 1, emergencies 1, stops 1).
- Rows whose driving differs from v12's: 26 of 60. Over those rows: 115 merging cars finished their merges -218.6 s in all, our cars spent -61.4 s below 5 m/s before merging, and made their last decisions -49.0 s in all.
- Calls: 201 asked, 28 confirmed, 14 done, 172 declined, 5 ended by the helper, 9 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 26 measured calls: helpers 29.17 s, the cars behind them 4.0 s (4 of them background cars, 3.06 s); hardest braking -1.678 m/s² by a helper and -1.278 m/s² behind one.

**v15-development** (15 rows)

- Gates passed: option 1 12 (v12 12), approved rule 12 (v12 12), v15 rules 12 (v12 12), recorded 11 (v12 11).
- Safety events: none (v12: cut_ins 2).
- Rows whose driving differs from v12's: 9 of 15. Over those rows: 21 merging cars finished their merges -63.7 s in all, our cars spent -37.3 s below 5 m/s before merging, and made their last decisions -28.6 s in all.
- Calls: 20 asked, 8 confirmed, 4 done, 12 declined, 0 ended by the helper, 4 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 8 measured calls: helpers 3.91 s, the cars behind them -1.7 s (4 of them background cars, -0.59 s); hardest braking -1.319 m/s² by a helper and -0.763 m/s² behind one.

**hivemind-p1: A1-adams-16of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 2; gained rows [7]), v15 rules 3 (v12 2; gained rows [7]), recorded 3 (v12 2; gained rows [7]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 3. Over those rows: 5 merging cars finished their merges +0.7 s in all, our cars spent +0.7 s below 5 m/s before merging, and made their last decisions +2.4 s in all.
- Calls: 14 asked, 1 confirmed, 0 done, 11 declined, 0 ended by the helper, 0 timed out, 3 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.01 s, the cars behind them -0.03 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and 0.0 m/s² behind one.

**hivemind-p1: A1-pasadena-16of16** (3 rows)

- Gates passed: option 1 2 (v12 2), approved rule 2 (v12 2), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 3. Over those rows: 5 merging cars finished their merges -14.2 s in all, our cars spent -20.8 s below 5 m/s before merging, and made their last decisions -8.4 s in all.
- Calls: 9 asked, 0 confirmed, 0 done, 8 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: A2-adams-12of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 3. Over those rows: 3 merging cars finished their merges -13.8 s in all, our cars spent -16.1 s below 5 m/s before merging, and made their last decisions -1.3 s in all.
- Calls: 6 asked, 1 confirmed, 1 done, 5 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.41 s, the cars behind them -0.26 s (1 of them background cars, -0.26 s); hardest braking -1.0 m/s² by a helper and -0.243 m/s² behind one.

**hivemind-p1: A2-adams-4of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 3. Over those rows: 3 merging cars finished their merges -2.7 s in all, our cars spent -2.8 s below 5 m/s before merging, and made their last decisions +4.2 s in all.
- Calls: 3 asked, 1 confirmed, 1 done, 2 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 1.65 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and None m/s² behind one.

**hivemind-p1: A2-adams-8of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 3. Over those rows: 3 merging cars finished their merges -14.3 s in all, our cars spent -16.6 s below 5 m/s before merging, and made their last decisions -7.2 s in all.
- Calls: 3 asked, 1 confirmed, 1 done, 2 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.41 s, the cars behind them -0.22 s (1 of them background cars, -0.22 s); hardest braking -1.0 m/s² by a helper and -0.182 m/s² behind one.

**hivemind-p1: A2-pasadena-12of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 3. Over those rows: 3 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 5 asked, 0 confirmed, 0 done, 4 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: A2-pasadena-4of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 3. Over those rows: 3 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 3 asked, 0 confirmed, 0 done, 3 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: A2-pasadena-8of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 3. Over those rows: 3 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 3 asked, 0 confirmed, 0 done, 2 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: A5-i110-16of16** (5 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 5 of 5. Over those rows: 9 merging cars finished their merges -17.6 s in all, our cars spent +24.1 s below 5 m/s before merging, and made their last decisions +25.8 s in all.
- Calls: 29 asked, 12 confirmed, 4 done, 17 declined, 3 ended by the helper, 5 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 12 measured calls: helpers 9.56 s, the cars behind them 3.27 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.0 m/s² behind one.

**hivemind-p1: A5-i110-8of16** (5 rows)

- Gates passed: option 1 3 (v12 4; lost rows [44]), approved rule 3 (v12 4; lost rows [44]), v15 rules 3 (v12 4; lost rows [44]), recorded 3 (v12 4; lost rows [44]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 3 of 5. Over those rows: 5 merging cars finished their merges -22.9 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions -4.3 s in all.
- Calls: 19 asked, 4 confirmed, 1 done, 15 declined, 0 ended by the helper, 3 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 4 measured calls: helpers 7.55 s, the cars behind them 0.05 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -0.82 m/s² behind one.

**hivemind-val: A1-adams-16of16** (6 rows)

- Gates passed: option 1 6 (v12 6), approved rule 6 (v12 5; gained rows [11]), v15 rules 6 (v12 5; gained rows [11]), recorded 6 (v12 5; gained rows [11]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 16 merging cars finished their merges +7.0 s in all, our cars spent +15.9 s below 5 m/s before merging, and made their last decisions +12.5 s in all.
- Calls: 28 asked, 1 confirmed, 0 done, 26 declined, 1 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A1-pasadena-16of16** (6 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 16 merging cars finished their merges +1.0 s in all, our cars spent -0.6 s below 5 m/s before merging, and made their last decisions +2.6 s in all.
- Calls: 27 asked, 1 confirmed, 0 done, 26 declined, 1 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.2 s, the cars behind them 0.04 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -0.904 m/s² behind one.

**hivemind-val: A2-adams-12of16** (6 rows)

- Gates passed: option 1 6 (v12 6), approved rule 6 (v12 6), v15 rules 6 (v12 6), recorded 6 (v12 6).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 12 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.1 s in all.
- Calls: 19 asked, 0 confirmed, 0 done, 19 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-adams-4of16** (6 rows)

- Gates passed: option 1 6 (v12 6), approved rule 6 (v12 6), v15 rules 6 (v12 6), recorded 5 (v12 6; lost rows [34]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 8 merging cars finished their merges -4.9 s in all, our cars spent -3.0 s below 5 m/s before merging, and made their last decisions +2.5 s in all.
- Calls: 3 asked, 1 confirmed, 1 done, 2 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 1.94 s, the cars behind them 0.99 s (1 of them background cars, 0.99 s); hardest braking -1.0 m/s² by a helper and -0.906 m/s² behind one.

**hivemind-val: A2-adams-8of16** (6 rows)

- Gates passed: option 1 5 (v12 6; lost rows [40]), approved rule 5 (v12 6; lost rows [40]), v15 rules 5 (v12 6; lost rows [40]), recorded 5 (v12 6; lost rows [40]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 9 merging cars finished their merges -9.8 s in all, our cars spent -9.6 s below 5 m/s before merging, and made their last decisions +3.1 s in all.
- Calls: 9 asked, 1 confirmed, 1 done, 8 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.8 s, the cars behind them -0.1 s (0 of them background cars, 0 s); hardest braking -1.678 m/s² by a helper and -1.086 m/s² behind one.

**hivemind-val: A2-pasadena-12of16** (6 rows)

- Gates passed: option 1 5 (v12 4; gained rows [25]), approved rule 5 (v12 4; gained rows [25]), v15 rules 4 (v12 3; gained rows [25]), recorded 4 (v12 3; gained rows [25]).
- Safety events: cut_ins 1, emergencies 1 (v12: cut_ins 1, emergencies 1).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 12 merging cars finished their merges +1.5 s in all, our cars spent +2.3 s below 5 m/s before merging, and made their last decisions +0.3 s in all.
- Calls: 19 asked, 0 confirmed, 0 done, 19 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-pasadena-4of16** (6 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 8 merging cars finished their merges -5.1 s in all, our cars spent -5.4 s below 5 m/s before merging, and made their last decisions +1.4 s in all.
- Calls: 3 asked, 1 confirmed, 1 done, 2 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 1.78 s, the cars behind them 0.9 s (1 of them background cars, 0.9 s); hardest braking -1.0 m/s² by a helper and -0.926 m/s² behind one.

**hivemind-val: A2-pasadena-8of16** (6 rows)

- Gates passed: option 1 6 (v12 6), approved rule 6 (v12 6), v15 rules 5 (v12 5), recorded 4 (v12 5; lost rows [22]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 9 merging cars finished their merges -9.7 s in all, our cars spent -10.1 s below 5 m/s before merging, and made their last decisions +0.6 s in all.
- Calls: 9 asked, 1 confirmed, 1 done, 8 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.84 s, the cars behind them -0.09 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -0.91 m/s² behind one.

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

**v15-development: v05-validation-i110-merge** (5 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 4 (v12 4), recorded 3 (v12 3).
- Safety events: none (v12: cut_ins 1).
- Rows whose driving differs from v12's: 4 of 5. Over those rows: 7 merging cars finished their merges -46.1 s in all, our cars spent -21.6 s below 5 m/s before merging, and made their last decisions -15.1 s in all.
- Calls: 18 asked, 8 confirmed, 4 done, 10 declined, 0 ended by the helper, 4 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 8 measured calls: helpers 3.91 s, the cars behind them -1.7 s (4 of them background cars, -0.59 s); hardest braking -1.319 m/s² by a helper and -0.763 m/s² behind one.

**v15-development: v12-val-la-nb-pasadena-model-merge-8of16-medium** (5 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 3 of 5. Over those rows: 7 merging cars finished their merges +0.2 s in all, our cars spent -0.2 s below 5 m/s before merging, and made their last decisions +0.7 s in all.
- Calls: 2 asked, 0 confirmed, 0 done, 2 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: v12-val-la-sb-adams-model-merge-8of16-medium** (5 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: none (v12: cut_ins 1).
- Rows whose driving differs from v12's: 2 of 5. Over those rows: 7 merging cars finished their merges -17.8 s in all, our cars spent -15.5 s below 5 m/s before merging, and made their last decisions -14.2 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

## rule:hivemind-v05-notice

**hivemind-val** (60 rows)

- Gates passed: option 1 53 (v12 52; gained rows [25]), approved rule 53 (v12 51; gained rows [11, 25]), v15 rules 49 (v12 47; gained rows [11, 25]), recorded 49 (v12 47; gained rows [11, 25]).
- Safety events: cut_ins 1, emergencies 1, stops 1 (v12: cut_ins 1, emergencies 1, stops 1).
- Rows whose driving differs from v12's: 10 of 60. Over those rows: 115 merging cars finished their merges +8.3 s in all, our cars spent +20.4 s below 5 m/s before merging, and made their last decisions +14.8 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A1-adams-16of16** (6 rows)

- Gates passed: option 1 6 (v12 6), approved rule 6 (v12 5; gained rows [11]), v15 rules 6 (v12 5; gained rows [11]), recorded 6 (v12 5; gained rows [11]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 16 merging cars finished their merges +7.0 s in all, our cars spent +15.9 s below 5 m/s before merging, and made their last decisions +12.5 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A1-pasadena-16of16** (6 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 16 merging cars finished their merges -0.2 s in all, our cars spent -0.6 s below 5 m/s before merging, and made their last decisions -0.1 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-adams-12of16** (6 rows)

- Gates passed: option 1 6 (v12 6), approved rule 6 (v12 6), v15 rules 6 (v12 6), recorded 6 (v12 6).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 12 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.1 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-adams-4of16** (6 rows)

- Gates passed: option 1 6 (v12 6), approved rule 6 (v12 6), v15 rules 6 (v12 6), recorded 6 (v12 6).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 8 merging cars finished their merges -0.1 s in all, our cars spent +1.9 s below 5 m/s before merging, and made their last decisions +0.4 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-adams-8of16** (6 rows)

- Gates passed: option 1 6 (v12 6), approved rule 6 (v12 6), v15 rules 6 (v12 6), recorded 6 (v12 6).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 9 merging cars finished their merges +0.0 s in all, our cars spent +0.7 s below 5 m/s before merging, and made their last decisions +0.5 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-pasadena-12of16** (6 rows)

- Gates passed: option 1 5 (v12 4; gained rows [25]), approved rule 5 (v12 4; gained rows [25]), v15 rules 4 (v12 3; gained rows [25]), recorded 4 (v12 3; gained rows [25]).
- Safety events: cut_ins 1, emergencies 1 (v12: cut_ins 1, emergencies 1).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 12 merging cars finished their merges +1.5 s in all, our cars spent +2.3 s below 5 m/s before merging, and made their last decisions +0.3 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-pasadena-4of16** (6 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 8 merging cars finished their merges +0.1 s in all, our cars spent +0.1 s below 5 m/s before merging, and made their last decisions +0.4 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A2-pasadena-8of16** (6 rows)

- Gates passed: option 1 6 (v12 6), approved rule 6 (v12 6), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 6. Over those rows: 9 merging cars finished their merges +0.0 s in all, our cars spent +0.1 s below 5 m/s before merging, and made their last decisions +0.7 s in all.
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

