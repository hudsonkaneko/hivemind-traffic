# Hive-mind benchmark step p4-01 (ledger phase hivemind-4)

Development rows and this track's own rows, SUMO only. Gate counts and movement are side by side. "Against v12" is the same row and seed under expert v12: negative seconds are sooner.

- **Charged:** 361.8 s and 814,905 decisions, 262 episodes on 16 workers (complete).

## rule:expert-v12

**hivemind-held-out** (80 rows)

- Gates passed: option 1 56, approved rule 53, v15 rules 48, recorded 46.
- Safety events: collisions 4, controlled_emergencies 4, cut_ins 3, emergencies 5.

**v15-development** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

**hivemind-held-out: A1-adams-16of16** (8 rows)

- Gates passed: option 1 6, approved rule 5, v15 rules 5, recorded 5.
- Safety events: collisions 1, controlled_emergencies 1, emergencies 1.

**hivemind-held-out: A1-pasadena-16of16** (8 rows)

- Gates passed: option 1 4, approved rule 4, v15 rules 2, recorded 2.
- Safety events: none.

**hivemind-held-out: A2-adams-12of16** (8 rows)

- Gates passed: option 1 6, approved rule 6, v15 rules 6, recorded 6.
- Safety events: collisions 1, controlled_emergencies 1, cut_ins 1, emergencies 2.

**hivemind-held-out: A2-adams-4of16** (8 rows)

- Gates passed: option 1 7, approved rule 7, v15 rules 7, recorded 7.
- Safety events: collisions 1, controlled_emergencies 1, cut_ins 1, emergencies 1.

**hivemind-held-out: A2-adams-8of16** (8 rows)

- Gates passed: option 1 7, approved rule 7, v15 rules 7, recorded 7.
- Safety events: collisions 1, controlled_emergencies 1, cut_ins 1, emergencies 1.

**hivemind-held-out: A2-pasadena-12of16** (8 rows)

- Gates passed: option 1 5, approved rule 4, v15 rules 2, recorded 2.
- Safety events: none.

**hivemind-held-out: A2-pasadena-4of16** (8 rows)

- Gates passed: option 1 7, approved rule 7, v15 rules 7, recorded 7.
- Safety events: none.

**hivemind-held-out: A2-pasadena-8of16** (8 rows)

- Gates passed: option 1 6, approved rule 5, v15 rules 4, recorded 4.
- Safety events: none.

**hivemind-held-out: A5-i110-16of16** (8 rows)

- Gates passed: option 1 3, approved rule 3, v15 rules 3, recorded 3.
- Safety events: none.

**hivemind-held-out: A5-i110-8of16** (8 rows)

- Gates passed: option 1 5, approved rule 5, v15 rules 5, recorded 3.
- Safety events: none.

**v15-development: v05-validation-i110-merge** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

## rule:hivemind-v05

**hivemind-held-out** (100 rows)

- Gates passed: option 1 80 (v12 70; gained rows [3, 13, 31, 39, 45, 53, 59, 61, 64, 69, 72, 76, 79, 90]; lost rows [11, 66, 70, 92]), approved rule 76 (v12 65; gained rows [3, 13, 31, 39, 45, 53, 59, 61, 64, 69, 72, 76, 79, 90]; lost rows [66, 70, 92]), v15 rules 71 (v12 60; gained rows [3, 13, 31, 39, 45, 53, 59, 61, 64, 69, 72, 76, 79, 90]; lost rows [66, 70, 92]), recorded 67 (v12 56; gained rows [3, 13, 31, 45, 53, 59, 61, 64, 69, 71, 72, 76, 79, 90]; lost rows [66, 70, 92]).
- Safety events: cut_ins 4 (v12: collisions 4, controlled_emergencies 4, cut_ins 3, emergencies 5).
- Rows whose driving differs from v12's: 61 of 100. Over those rows: 184 merging cars finished their merges -403.3 s in all, our cars spent -190.5 s below 5 m/s before merging, and made their last decisions +681.2 s in all.
- Calls: 334 asked, 67 confirmed, 33 done, 262 declined, 7 ended by the helper, 18 timed out, 14 cancelled, 0 not worth it.
- Who paid, over 67 measured calls: helpers 60.92 s, the cars behind them 6.16 s (16 of them background cars, 1.56 s); hardest braking -1.6 m/s² by a helper and -1.331 m/s² behind one.

**hivemind-held-out: A1-adams-16of16** (8 rows)

- Gates passed: option 1 6 (v12 6; gained rows [13]; lost rows [11]), approved rule 6 (v12 5; gained rows [13]), v15 rules 6 (v12 5; gained rows [13]), recorded 6 (v12 5; gained rows [13]).
- Safety events: none (v12: collisions 1, controlled_emergencies 1, emergencies 1).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 19 merging cars finished their merges -12.5 s in all, our cars spent -15.4 s below 5 m/s before merging, and made their last decisions +329.2 s in all.
- Calls: 25 asked, 3 confirmed, 0 done, 20 declined, 1 ended by the helper, 0 timed out, 4 cancelled, 0 not worth it.
- Who paid, over 3 measured calls: helpers 0.04 s, the cars behind them -0.04 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and 0.0 m/s² behind one.

**hivemind-held-out: A1-pasadena-16of16** (8 rows)

- Gates passed: option 1 5 (v12 4; gained rows [3]), approved rule 5 (v12 4; gained rows [3]), v15 rules 3 (v12 2; gained rows [3]), recorded 3 (v12 2; gained rows [3]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 7 of 8. Over those rows: 21 merging cars finished their merges -11.9 s in all, our cars spent -9.8 s below 5 m/s before merging, and made their last decisions +0.5 s in all.
- Calls: 24 asked, 2 confirmed, 0 done, 22 declined, 0 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 2 measured calls: helpers 1.41 s, the cars behind them -0.06 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and 0.0 m/s² behind one.

**hivemind-held-out: A2-adams-12of16** (8 rows)

- Gates passed: option 1 8 (v12 6; gained rows [59, 61]), approved rule 8 (v12 6; gained rows [59, 61]), v15 rules 8 (v12 6; gained rows [59, 61]), recorded 8 (v12 6; gained rows [59, 61]).
- Safety events: cut_ins 2 (v12: collisions 1, controlled_emergencies 1, cut_ins 1, emergencies 2).
- Rows whose driving differs from v12's: 7 of 8. Over those rows: 15 merging cars finished their merges -46.3 s in all, our cars spent -49.3 s below 5 m/s before merging, and made their last decisions +223.8 s in all.
- Calls: 19 asked, 4 confirmed, 1 done, 14 declined, 1 ended by the helper, 0 timed out, 3 cancelled, 0 not worth it.
- Who paid, over 4 measured calls: helpers 1.35 s, the cars behind them 0.82 s (2 of them background cars, -0.03 s); hardest braking -1.495 m/s² by a helper and -1.045 m/s² behind one.

**hivemind-held-out: A2-adams-4of16** (8 rows)

- Gates passed: option 1 8 (v12 7; gained rows [45]), approved rule 8 (v12 7; gained rows [45]), v15 rules 8 (v12 7; gained rows [45]), recorded 8 (v12 7; gained rows [45]).
- Safety events: cut_ins 1 (v12: collisions 1, controlled_emergencies 1, cut_ins 1, emergencies 1).
- Rows whose driving differs from v12's: 1 of 8. Over those rows: 7 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +70.5 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-held-out: A2-adams-8of16** (8 rows)

- Gates passed: option 1 8 (v12 7; gained rows [53]), approved rule 8 (v12 7; gained rows [53]), v15 rules 8 (v12 7; gained rows [53]), recorded 8 (v12 7; gained rows [53]).
- Safety events: cut_ins 1 (v12: collisions 1, controlled_emergencies 1, cut_ins 1, emergencies 1).
- Rows whose driving differs from v12's: 3 of 8. Over those rows: 12 merging cars finished their merges +2.1 s in all, our cars spent +3.2 s below 5 m/s before merging, and made their last decisions +156.9 s in all.
- Calls: 12 asked, 3 confirmed, 1 done, 7 declined, 1 ended by the helper, 0 timed out, 3 cancelled, 0 not worth it.
- Who paid, over 3 measured calls: helpers 1.68 s, the cars behind them 0.0 s (1 of them background cars, 0.0 s); hardest braking -1.0 m/s² by a helper and 0.0 m/s² behind one.

**hivemind-held-out: A2-pasadena-12of16** (8 rows)

- Gates passed: option 1 6 (v12 5; gained rows [39]), approved rule 5 (v12 4; gained rows [39]), v15 rules 3 (v12 2; gained rows [39]), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 6 of 8. Over those rows: 17 merging cars finished their merges -21.5 s in all, our cars spent -17.0 s below 5 m/s before merging, and made their last decisions -10.3 s in all.
- Calls: 14 asked, 3 confirmed, 2 done, 11 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 3 measured calls: helpers 2.69 s, the cars behind them 0.73 s (1 of them background cars, -0.04 s); hardest braking -1.6 m/s² by a helper and -0.949 m/s² behind one.

**hivemind-held-out: A2-pasadena-4of16** (8 rows)

- Gates passed: option 1 7 (v12 7), approved rule 7 (v12 7), v15 rules 7 (v12 7), recorded 7 (v12 7).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 8. Over those rows: 8 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.1 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-held-out: A2-pasadena-8of16** (8 rows)

- Gates passed: option 1 7 (v12 6; gained rows [31]), approved rule 6 (v12 5; gained rows [31]), v15 rules 5 (v12 4; gained rows [31]), recorded 5 (v12 4; gained rows [31]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 5 of 8. Over those rows: 14 merging cars finished their merges -1.4 s in all, our cars spent -0.4 s below 5 m/s before merging, and made their last decisions +11.9 s in all.
- Calls: 8 asked, 3 confirmed, 2 done, 5 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 3 measured calls: helpers 2.83 s, the cars behind them 0.65 s (1 of them background cars, -0.04 s); hardest braking -1.56 m/s² by a helper and -1.027 m/s² behind one.

**hivemind-held-out: A5-i110-16of16** (8 rows)

- Gates passed: option 1 6 (v12 3; gained rows [72, 76, 79]), approved rule 6 (v12 3; gained rows [72, 76, 79]), v15 rules 6 (v12 3; gained rows [72, 76, 79]), recorded 6 (v12 3; gained rows [72, 76, 79]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 21 merging cars finished their merges -175.5 s in all, our cars spent -61.4 s below 5 m/s before merging, and made their last decisions -34.7 s in all.
- Calls: 61 asked, 28 confirmed, 15 done, 33 declined, 2 ended by the helper, 11 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 28 measured calls: helpers 33.79 s, the cars behind them 6.48 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.331 m/s² behind one.

**hivemind-held-out: A5-i110-8of16** (8 rows)

- Gates passed: option 1 5 (v12 5; gained rows [64, 69]; lost rows [66, 70]), approved rule 5 (v12 5; gained rows [64, 69]; lost rows [66, 70]), v15 rules 5 (v12 5; gained rows [64, 69]; lost rows [66, 70]), recorded 4 (v12 3; gained rows [64, 69, 71]; lost rows [66, 70]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 7 of 8. Over those rows: 14 merging cars finished their merges -75.0 s in all, our cars spent -22.6 s below 5 m/s before merging, and made their last decisions -32.0 s in all.
- Calls: 61 asked, 15 confirmed, 8 done, 46 declined, 2 ended by the helper, 5 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 15 measured calls: helpers 12.23 s, the cars behind them -1.95 s (6 of them background cars, 0.12 s); hardest braking -1.0 m/s² by a helper and -1.157 m/s² behind one.

**hivemind-held-out: C1-i110-8of16-loss-10** (5 rows)

- Gates passed: option 1 3 (v12 3; gained rows [90]; lost rows [92]), approved rule 3 (v12 3; gained rows [90]; lost rows [92]), v15 rules 3 (v12 3; gained rows [90]; lost rows [92]), recorded 2 (v12 2; gained rows [90]; lost rows [92]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 4 of 5. Over those rows: 9 merging cars finished their merges -61.3 s in all, our cars spent -17.8 s below 5 m/s before merging, and made their last decisions -35.5 s in all.
- Calls: 38 asked, 6 confirmed, 4 done, 32 declined, 0 ended by the helper, 2 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 6 measured calls: helpers 4.91 s, the cars behind them -0.48 s (5 of them background cars, 1.56 s); hardest braking -1.0 m/s² by a helper and -1.154 m/s² behind one.

**hivemind-held-out: C1-i110-8of16-loss-30-late-300ms** (5 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 5. Over those rows: 9 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 66 asked, 0 confirmed, 0 done, 66 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-held-out: C1-pasadena-8of16-loss-10** (5 rows)

- Gates passed: option 1 4 (v12 4), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 5. Over those rows: 9 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.4 s in all.
- Calls: 3 asked, 0 confirmed, 0 done, 3 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-held-out: C1-pasadena-8of16-loss-30-late-300ms** (5 rows)

- Gates passed: option 1 4 (v12 4), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 5. Over those rows: 9 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.4 s in all.
- Calls: 3 asked, 0 confirmed, 0 done, 3 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

## rule:hivemind-v05-notice

**hivemind-held-out** (80 rows)

- Gates passed: option 1 60 (v12 56; gained rows [13, 45, 53, 59, 61]; lost rows [11]), approved rule 58 (v12 53; gained rows [13, 45, 53, 59, 61]), v15 rules 53 (v12 48; gained rows [13, 45, 53, 59, 61]), recorded 51 (v12 46; gained rows [13, 45, 53, 59, 61]).
- Safety events: cut_ins 3 (v12: collisions 4, controlled_emergencies 4, cut_ins 3, emergencies 5).
- Rows whose driving differs from v12's: 32 of 80. Over those rows: 148 merging cars finished their merges -84.2 s in all, our cars spent -83.3 s below 5 m/s before merging, and made their last decisions +751.7 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-held-out: A1-adams-16of16** (8 rows)

- Gates passed: option 1 6 (v12 6; gained rows [13]; lost rows [11]), approved rule 6 (v12 5; gained rows [13]), v15 rules 6 (v12 5; gained rows [13]), recorded 6 (v12 5; gained rows [13]).
- Safety events: none (v12: collisions 1, controlled_emergencies 1, emergencies 1).
- Rows whose driving differs from v12's: 8 of 8. Over those rows: 19 merging cars finished their merges -12.4 s in all, our cars spent -15.1 s below 5 m/s before merging, and made their last decisions +327.9 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-held-out: A1-pasadena-16of16** (8 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 7 of 8. Over those rows: 21 merging cars finished their merges -15.3 s in all, our cars spent -11.7 s below 5 m/s before merging, and made their last decisions -7.2 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-held-out: A2-adams-12of16** (8 rows)

- Gates passed: option 1 8 (v12 6; gained rows [59, 61]), approved rule 8 (v12 6; gained rows [59, 61]), v15 rules 8 (v12 6; gained rows [59, 61]), recorded 8 (v12 6; gained rows [59, 61]).
- Safety events: cut_ins 1 (v12: collisions 1, controlled_emergencies 1, cut_ins 1, emergencies 2).
- Rows whose driving differs from v12's: 5 of 8. Over those rows: 15 merging cars finished their merges -40.7 s in all, our cars spent -47.6 s below 5 m/s before merging, and made their last decisions +223.4 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-held-out: A2-adams-4of16** (8 rows)

- Gates passed: option 1 8 (v12 7; gained rows [45]), approved rule 8 (v12 7; gained rows [45]), v15 rules 8 (v12 7; gained rows [45]), recorded 8 (v12 7; gained rows [45]).
- Safety events: cut_ins 1 (v12: collisions 1, controlled_emergencies 1, cut_ins 1, emergencies 1).
- Rows whose driving differs from v12's: 1 of 8. Over those rows: 7 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +70.5 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-held-out: A2-adams-8of16** (8 rows)

- Gates passed: option 1 8 (v12 7; gained rows [53]), approved rule 8 (v12 7; gained rows [53]), v15 rules 8 (v12 7; gained rows [53]), recorded 8 (v12 7; gained rows [53]).
- Safety events: cut_ins 1 (v12: collisions 1, controlled_emergencies 1, cut_ins 1, emergencies 1).
- Rows whose driving differs from v12's: 1 of 8. Over those rows: 12 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +147.5 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-held-out: A2-pasadena-12of16** (8 rows)

- Gates passed: option 1 5 (v12 5), approved rule 4 (v12 4), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 6 of 8. Over those rows: 17 merging cars finished their merges -15.8 s in all, our cars spent -8.9 s below 5 m/s before merging, and made their last decisions -11.4 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-held-out: A2-pasadena-4of16** (8 rows)

- Gates passed: option 1 7 (v12 7), approved rule 7 (v12 7), v15 rules 7 (v12 7), recorded 7 (v12 7).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 8. Over those rows: 8 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.1 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-held-out: A2-pasadena-8of16** (8 rows)

- Gates passed: option 1 6 (v12 6), approved rule 5 (v12 5), v15 rules 4 (v12 4), recorded 4 (v12 4).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 3 of 8. Over those rows: 14 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.9 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-held-out: A5-i110-16of16** (8 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 8. Over those rows: 21 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-held-out: A5-i110-8of16** (8 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 8. Over those rows: 14 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

