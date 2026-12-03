# Hive-mind benchmark step rx-01 (ledger phase hivemind-12)

Development rows and this track's own rows, SUMO only. Gate counts and movement are side by side. "Against v12" is the same row and seed under expert v12: negative seconds are sooner.

- **Charged:** 43.9 s and 42,079 decisions, 10 episodes on 16 workers (complete).

## rule:expert-v12

**v15-development** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

**v15-development: v05-validation-i110-merge** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

## rule:hivemind-v07-watch-gap10-relax

**hivemind-train** (8 rows)

- Gates passed: option 1 2, approved rule 2, v15 rules 2, recorded 2.
- Safety events: none.
- Calls: 35 asked, 15 confirmed, 6 done, 20 declined, 4 ended by the helper, 5 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 15 measured calls: helpers 3.66 s, the cars behind them -6.5 s (1 of them background cars, -0.28 s); hardest braking -1.0 m/s² by a helper and -1.079 m/s² behind one.

**hivemind-train: A5-i110-16of16** (4 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: none.
- Calls: 25 asked, 9 confirmed, 4 done, 16 declined, 3 ended by the helper, 2 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 9 measured calls: helpers 1.82 s, the cars behind them -1.29 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.009 m/s² behind one.

**hivemind-train: A5-i110-8of16** (4 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: none.
- Calls: 10 asked, 6 confirmed, 2 done, 4 declined, 1 ended by the helper, 3 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 6 measured calls: helpers 1.84 s, the cars behind them -5.21 s (1 of them background cars, -0.28 s); hardest braking -1.0 m/s² by a helper and -1.079 m/s² behind one.

