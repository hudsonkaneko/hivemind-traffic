# Hive-mind benchmark step tc-01 (ledger phase hivemind-9)

Development rows and this track's own rows, SUMO only. Gate counts and movement are side by side. "Against v12" is the same row and seed under expert v12: negative seconds are sooner.

- **Charged:** 252.5 s and 376,791 decisions, 82 episodes on 16 workers (complete).

## rule:expert-v12

**v15-development** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

**v15-development: v05-validation-i110-merge** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

## rule:hivemind-v05

**hivemind-confirm-i110** (40 rows)

- Gates passed: option 1 29, approved rule 29, v15 rules 29, recorded 28.
- Safety events: cut_ins 3, stops 1.
- Calls: 296 asked, 90 confirmed, 44 done, 206 declined, 14 ended by the helper, 32 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 89 measured calls: helpers 78.67 s, the cars behind them 13.17 s (4 of them background cars, 0.29 s); hardest braking -2.509 m/s² by a helper and -4.5 m/s² behind one.

**hivemind-confirm-i110: A5-i110-16of16** (20 rows)

- Gates passed: option 1 17, approved rule 17, v15 rules 17, recorded 17.
- Safety events: stops 1.
- Calls: 188 asked, 72 confirmed, 34 done, 116 declined, 11 ended by the helper, 27 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 71 measured calls: helpers 61.21 s, the cars behind them 12.28 s (0 of them background cars, 0 s); hardest braking -1.222 m/s² by a helper and -1.232 m/s² behind one.

**hivemind-confirm-i110: A5-i110-8of16** (20 rows)

- Gates passed: option 1 12, approved rule 12, v15 rules 12, recorded 11.
- Safety events: cut_ins 3.
- Calls: 108 asked, 18 confirmed, 10 done, 90 declined, 3 ended by the helper, 5 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 18 measured calls: helpers 17.46 s, the cars behind them 0.89 s (4 of them background cars, 0.29 s); hardest braking -2.509 m/s² by a helper and -4.5 m/s² behind one.

## rule:hivemind-v05-30s

**hivemind-confirm-i110** (40 rows)

- Gates passed: option 1 30, approved rule 30, v15 rules 30, recorded 29.
- Safety events: cut_ins 3.
- Calls: 255 asked, 55 confirmed, 47 done, 200 declined, 2 ended by the helper, 6 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 55 measured calls: helpers 67.92 s, the cars behind them 11.31 s (3 of them background cars, 0.47 s); hardest braking -1.0 m/s² by a helper and -4.5 m/s² behind one.

**hivemind-confirm-i110: A5-i110-16of16** (20 rows)

- Gates passed: option 1 18, approved rule 18, v15 rules 18, recorded 18.
- Safety events: none.
- Calls: 154 asked, 42 confirmed, 37 done, 112 declined, 0 ended by the helper, 5 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 42 measured calls: helpers 46.66 s, the cars behind them 10.17 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.21 m/s² behind one.

**hivemind-confirm-i110: A5-i110-8of16** (20 rows)

- Gates passed: option 1 12, approved rule 12, v15 rules 12, recorded 11.
- Safety events: cut_ins 3.
- Calls: 101 asked, 13 confirmed, 10 done, 88 declined, 2 ended by the helper, 1 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 13 measured calls: helpers 21.26 s, the cars behind them 1.14 s (3 of them background cars, 0.47 s); hardest braking -1.0 m/s² by a helper and -4.5 m/s² behind one.

