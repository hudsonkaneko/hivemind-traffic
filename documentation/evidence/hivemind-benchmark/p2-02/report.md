# Hive-mind benchmark step p2-02 (ledger phase hivemind-2)

Development rows and this track's own rows, SUMO only. Gate counts and movement are side by side. "Against v12" is the same row and seed under expert v12: negative seconds are sooner.

- **Charged:** 90.6 s and 217,396 decisions, 81 episodes on 16 workers (complete).

## rule:expert-v12

**v15-development** (31 rows)

- Gates passed: option 1 31, approved rule 31, v15 rules 31, recorded 26.
- Safety events: cut_ins 1.

**v15-development: ramp-eval-train-2-lane-ramp120-ramp-started** (5 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 5, recorded 4.
- Safety events: none.

**v15-development: ramp-eval-validation-2-lane-ramp180-ramp-started** (5 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 5, recorded 2.
- Safety events: none.

**v15-development: ramp-eval-validation-4-lane-ramp180-ramp-started** (5 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 5, recorded 4.
- Safety events: none.

**v15-development: v02-development-60mph-cruise** (5 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 5, recorded 5.
- Safety events: none.

**v15-development: v05-val-0-cruise** (5 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 5, recorded 5.
- Safety events: none.

**v15-development: v05-val-0-passing** (5 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 5, recorded 5.
- Safety events: none.

**v15-development: v05-validation-i110-merge** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

## rule:hivemind-v03

**hivemind-p1** (34 rows)

- Gates passed: option 1 28 (v12 30; lost rows [26, 44]), approved rule 27 (v12 29; lost rows [26, 44]), v15 rules 27 (v12 29; lost rows [26, 44]), recorded 27 (v12 29; lost rows [26, 44]).
- Safety events: collisions 1, controlled_emergencies 1, emergencies 1 (v12: none).
- Rows whose driving differs from v12's: 12 of 34. Over those rows: 41 merging cars finished their merges -68.3 s in all, our cars spent -11.3 s below 5 m/s before merging, and made their last decisions -37.5 s in all.
- Calls: 94 asked, 20 confirmed, 8 done, 70 declined, 3 ended by the helper, 8 timed out, 5 cancelled, 0 not worth it.
- Who paid, over 20 measured calls: helpers 19.59 s, the cars behind them 2.82 s (2 of them background cars, -0.48 s); hardest braking -1.0 m/s² by a helper and -1.0 m/s² behind one.

**v15-development** (15 rows)

- Gates passed: option 1 12 (v12 12), approved rule 12 (v12 12), v15 rules 12 (v12 12), recorded 11 (v12 11).
- Safety events: cut_ins 1 (v12: cut_ins 2).
- Rows whose driving differs from v12's: 5 of 15. Over those rows: 21 merging cars finished their merges -46.0 s in all, our cars spent -21.5 s below 5 m/s before merging, and made their last decisions -15.0 s in all.
- Calls: 25 asked, 9 confirmed, 4 done, 16 declined, 0 ended by the helper, 4 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 9 measured calls: helpers 3.91 s, the cars behind them -1.71 s (5 of them background cars, -0.59 s); hardest braking -1.319 m/s² by a helper and -0.763 m/s² behind one.

**hivemind-p1: A1-adams-16of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 2 (v12 2), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 3. Over those rows: 5 merging cars finished their merges +0.3 s in all, our cars spent +0.1 s below 5 m/s before merging, and made their last decisions +1.3 s in all.
- Calls: 14 asked, 1 confirmed, 0 done, 12 declined, 0 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.01 s, the cars behind them -0.03 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and 0.0 m/s² behind one.

**hivemind-p1: A1-pasadena-16of16** (3 rows)

- Gates passed: option 1 2 (v12 2), approved rule 2 (v12 2), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 3. Over those rows: 5 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 9 asked, 0 confirmed, 0 done, 8 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: A2-adams-12of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 3. Over those rows: 3 merging cars finished their merges -13.8 s in all, our cars spent -16.1 s below 5 m/s before merging, and made their last decisions -1.3 s in all.
- Calls: 6 asked, 1 confirmed, 1 done, 5 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.41 s, the cars behind them -0.26 s (1 of them background cars, -0.26 s); hardest braking -1.0 m/s² by a helper and -0.243 m/s² behind one.

**hivemind-p1: A2-adams-4of16** (3 rows)

- Gates passed: option 1 2 (v12 3; lost rows [26]), approved rule 2 (v12 3; lost rows [26]), v15 rules 2 (v12 3; lost rows [26]), recorded 2 (v12 3; lost rows [26]).
- Safety events: collisions 1, controlled_emergencies 1, emergencies 1 (v12: none).
- Rows whose driving differs from v12's: 1 of 3. Over those rows: 2 merging cars finished their merges +0.0 s in all, our cars spent -2.8 s below 5 m/s before merging, and made their last decisions -51.8 s in all.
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

**v15-development: v05-validation-i110-merge** (5 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 4 (v12 4), recorded 3 (v12 3).
- Safety events: none (v12: cut_ins 1).
- Rows whose driving differs from v12's: 4 of 5. Over those rows: 7 merging cars finished their merges -46.1 s in all, our cars spent -21.6 s below 5 m/s before merging, and made their last decisions -15.1 s in all.
- Calls: 18 asked, 8 confirmed, 4 done, 10 declined, 0 ended by the helper, 4 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 8 measured calls: helpers 3.91 s, the cars behind them -1.7 s (4 of them background cars, -0.59 s); hardest braking -1.319 m/s² by a helper and -0.763 m/s² behind one.

**v15-development: v12-val-la-nb-pasadena-model-merge-8of16-medium** (5 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 5. Over those rows: 7 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 2 asked, 0 confirmed, 0 done, 2 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: v12-val-la-sb-adams-model-merge-8of16-medium** (5 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: cut_ins 1 (v12: cut_ins 1).
- Rows whose driving differs from v12's: 1 of 5. Over those rows: 7 merging cars finished their merges +0.1 s in all, our cars spent +0.1 s below 5 m/s before merging, and made their last decisions +0.1 s in all.
- Calls: 5 asked, 1 confirmed, 0 done, 4 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers -0.0 s, the cars behind them -0.01 s (1 of them background cars, -0.01 s); hardest braking 0.0 m/s² by a helper and 0.0 m/s² behind one.

