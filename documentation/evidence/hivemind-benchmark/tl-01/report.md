# Hive-mind benchmark step tl-01 (ledger phase hivemind-8)

Development rows and this track's own rows, SUMO only. Gate counts and movement are side by side. "Against v12" is the same row and seed under expert v12: negative seconds are sooner.

- **Charged:** 281.6 s and 405,305 decisions, 125 episodes on 16 workers (complete).

## rule:expert-v12

**v15-development** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

**v15-development: v05-validation-i110-merge** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

## rule:hivemind-v05

**hivemind-val** (3 rows)

- Gates passed: option 1 3, approved rule 3, v15 rules 2, recorded 2.
- Safety events: none.
- Calls: 13 asked, 3 confirmed, 2 done, 9 declined, 0 ended by the helper, 1 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 3 measured calls: helpers 3.24 s, the cars behind them 1.27 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.039 m/s² behind one.

**hivemind-val: A1-adams-16of16** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: none.
- Calls: 5 asked, 0 confirmed, 0 done, 4 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A1-pasadena-16of16** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 0, recorded 0.
- Safety events: none.
- Calls: 5 asked, 0 confirmed, 0 done, 5 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-val: A5-i110-16of16** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: none.
- Calls: 3 asked, 3 confirmed, 2 done, 0 declined, 0 ended by the helper, 1 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 3 measured calls: helpers 3.24 s, the cars behind them 1.27 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.039 m/s² behind one.

## rule:hivemind-v05-30s

**hivemind-train** (120 rows)

- Gates passed: option 1 99, approved rule 95, v15 rules 87, recorded 85.
- Safety events: cut_ins 3, stops 1.
- Calls: 388 asked, 67 confirmed, 39 done, 313 declined, 10 ended by the helper, 4 timed out, 22 cancelled, 0 not worth it.
- Who paid, over 67 measured calls: helpers 60.2 s, the cars behind them 13.35 s (12 of them background cars, 2.9 s); hardest braking -4.5 m/s² by a helper and -4.5 m/s² behind one.

**hivemind-train: A1-adams-16of16** (12 rows)

- Gates passed: option 1 12, approved rule 10, v15 rules 10, recorded 10.
- Safety events: none.
- Calls: 56 asked, 3 confirmed, 0 done, 50 declined, 1 ended by the helper, 0 timed out, 5 cancelled, 0 not worth it.
- Who paid, over 3 measured calls: helpers 0.05 s, the cars behind them -0.06 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -0.004 m/s² behind one.

**hivemind-train: A1-pasadena-16of16** (12 rows)

- Gates passed: option 1 7, approved rule 7, v15 rules 4, recorded 4.
- Safety events: none.
- Calls: 49 asked, 3 confirmed, 0 done, 46 declined, 0 ended by the helper, 0 timed out, 3 cancelled, 0 not worth it.
- Who paid, over 3 measured calls: helpers 0.05 s, the cars behind them -0.03 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -0.032 m/s² behind one.

**hivemind-train: A2-adams-12of16** (12 rows)

- Gates passed: option 1 12, approved rule 11, v15 rules 11, recorded 11.
- Safety events: none.
- Calls: 38 asked, 4 confirmed, 1 done, 33 declined, 1 ended by the helper, 0 timed out, 3 cancelled, 0 not worth it.
- Who paid, over 4 measured calls: helpers 0.75 s, the cars behind them 0.04 s (2 of them background cars, 0.05 s); hardest braking -1.0 m/s² by a helper and -4.062 m/s² behind one.

**hivemind-train: A2-adams-4of16** (12 rows)

- Gates passed: option 1 10, approved rule 10, v15 rules 10, recorded 10.
- Safety events: stops 1.
- Calls: 14 asked, 4 confirmed, 2 done, 9 declined, 1 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 4 measured calls: helpers 3.76 s, the cars behind them 0.91 s (1 of them background cars, 0.05 s); hardest braking -1.567 m/s² by a helper and -4.062 m/s² behind one.

**hivemind-train: A2-adams-8of16** (12 rows)

- Gates passed: option 1 10, approved rule 9, v15 rules 9, recorded 8.
- Safety events: cut_ins 1.
- Calls: 22 asked, 5 confirmed, 3 done, 15 declined, 1 ended by the helper, 0 timed out, 3 cancelled, 0 not worth it.
- Who paid, over 5 measured calls: helpers 2.81 s, the cars behind them 0.21 s (3 of them background cars, 0.27 s); hardest braking -1.483 m/s² by a helper and -4.5 m/s² behind one.

**hivemind-train: A2-pasadena-12of16** (12 rows)

- Gates passed: option 1 9, approved rule 9, v15 rules 7, recorded 7.
- Safety events: none.
- Calls: 29 asked, 3 confirmed, 1 done, 26 declined, 0 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 3 measured calls: helpers 0.82 s, the cars behind them -0.03 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -0.032 m/s² behind one.

**hivemind-train: A2-pasadena-4of16** (12 rows)

- Gates passed: option 1 11, approved rule 11, v15 rules 9, recorded 9.
- Safety events: none.
- Calls: 13 asked, 3 confirmed, 1 done, 10 declined, 0 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 3 measured calls: helpers 2.29 s, the cars behind them -0.01 s (1 of them background cars, 0.01 s); hardest braking -1.0 m/s² by a helper and -1.23 m/s² behind one.

**hivemind-train: A2-pasadena-8of16** (12 rows)

- Gates passed: option 1 9, approved rule 9, v15 rules 8, recorded 8.
- Safety events: cut_ins 2.
- Calls: 16 asked, 3 confirmed, 2 done, 12 declined, 0 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 3 measured calls: helpers 1.9 s, the cars behind them -0.05 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.194 m/s² behind one.

**hivemind-train: A5-i110-16of16** (12 rows)

- Gates passed: option 1 11, approved rule 11, v15 rules 11, recorded 10.
- Safety events: none.
- Calls: 89 asked, 24 confirmed, 19 done, 65 declined, 3 ended by the helper, 2 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 24 measured calls: helpers 34.18 s, the cars behind them 15.55 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.194 m/s² behind one.

**hivemind-train: A5-i110-8of16** (12 rows)

- Gates passed: option 1 8, approved rule 8, v15 rules 8, recorded 8.
- Safety events: none.
- Calls: 62 asked, 15 confirmed, 10 done, 47 declined, 3 ended by the helper, 2 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 15 measured calls: helpers 13.6 s, the cars behind them -3.2 s (5 of them background cars, 2.51 s); hardest braking -4.5 m/s² by a helper and -4.5 m/s² behind one.

