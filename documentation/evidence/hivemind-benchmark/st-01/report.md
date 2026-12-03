# Hive-mind benchmark step st-01 (ledger phase hivemind-13)

Development rows and this track's own rows, SUMO only. Gate counts and movement are side by side. "Against v12" is the same row and seed under expert v12: negative seconds are sooner.

- **Charged:** 42.2 s and 42,580 decisions, 10 episodes on 16 workers (complete).

## rule:expert-v12

**v15-development** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

**v15-development: v05-validation-i110-merge** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

## rule:hivemind-v08-steer

**hivemind-train** (8 rows)

- Gates passed: option 1 6, approved rule 6, v15 rules 6, recorded 6.
- Safety events: none.
- Calls: 45 asked, 17 confirmed, 6 done, 28 declined, 2 ended by the helper, 9 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 17 measured calls: helpers 8.13 s, the cars behind them -5.04 s (1 of them background cars, -0.26 s); hardest braking -1.0 m/s² by a helper and -4.5 m/s² behind one.

**hivemind-train: A5-i110-16of16** (4 rows)

- Gates passed: option 1 4, approved rule 4, v15 rules 4, recorded 4.
- Safety events: none.
- Calls: 34 asked, 10 confirmed, 4 done, 24 declined, 2 ended by the helper, 4 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 10 measured calls: helpers 2.3 s, the cars behind them 0.01 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.0 m/s² behind one.

**hivemind-train: A5-i110-8of16** (4 rows)

- Gates passed: option 1 2, approved rule 2, v15 rules 2, recorded 2.
- Safety events: none.
- Calls: 11 asked, 7 confirmed, 2 done, 4 declined, 0 ended by the helper, 5 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 7 measured calls: helpers 5.82 s, the cars behind them -5.05 s (1 of them background cars, -0.26 s); hardest braking -1.0 m/s² by a helper and -4.5 m/s² behind one.

