# Hive-mind benchmark step p0-01 (ledger phase hivemind-5)

Development rows and this track's own rows, SUMO only. Gate counts and movement are side by side. "Against v12" is the same row and seed under expert v12: negative seconds are sooner.

- **Charged:** 73.7 s and 137,043 decisions, 32 episodes on 16 workers (complete).

## rule:expert-v12

**v15-development** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

**v15-development: v05-validation-i110-merge** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

## rule:hivemind-v05-probe

**hivemind-val** (30 rows)

- Gates passed: option 1 25 (v12 25; gained rows [25]; lost rows [57]), approved rule 25 (v12 24; gained rows [11, 25]; lost rows [57]), v15 rules 22 (v12 21; gained rows [11, 25]; lost rows [57]), recorded 21 (v12 21; gained rows [11, 25]; lost rows [55, 57]).
- Safety events: cut_ins 1, emergencies 1, stops 2 (v12: cut_ins 1, emergencies 1, stops 1).
- Rows whose driving differs from v12's: 12 of 30. Over those rows: 72 merging cars finished their merges -96.0 s in all, our cars spent -15.5 s below 5 m/s before merging, and made their last decisions -18.3 s in all.
- Calls: 154 asked, 16 confirmed, 7 done, 137 declined, 3 ended by the helper, 6 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 15 measured calls: helpers 12.96 s, the cars behind them 0.17 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.039 m/s² behind one.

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

**hivemind-val: A2-pasadena-12of16** (6 rows)

- Gates passed: option 1 5 (v12 4; gained rows [25]), approved rule 5 (v12 4; gained rows [25]), v15 rules 4 (v12 3; gained rows [25]), recorded 4 (v12 3; gained rows [25]).
- Safety events: cut_ins 1, emergencies 1 (v12: cut_ins 1, emergencies 1).
- Rows whose driving differs from v12's: 2 of 6. Over those rows: 12 merging cars finished their merges +1.5 s in all, our cars spent +2.3 s below 5 m/s before merging, and made their last decisions +0.3 s in all.
- Calls: 19 asked, 0 confirmed, 0 done, 19 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A5-i110-16of16** (6 rows)

- Gates passed: option 1 4 (v12 5; lost rows [57]), approved rule 4 (v12 5; lost rows [57]), v15 rules 4 (v12 5; lost rows [57]), recorded 3 (v12 5; lost rows [55, 57]).
- Safety events: stops 2 (v12: stops 1).
- Rows whose driving differs from v12's: 6 of 6. Over those rows: 16 merging cars finished their merges -105.5 s in all, our cars spent -33.1 s below 5 m/s before merging, and made their last decisions -33.8 s in all.
- Calls: 61 asked, 14 confirmed, 7 done, 47 declined, 1 ended by the helper, 6 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 14 measured calls: helpers 12.76 s, the cars behind them 0.12 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.039 m/s² behind one.

