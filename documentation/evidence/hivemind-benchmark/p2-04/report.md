# Hive-mind benchmark step p2-04 (ledger phase hivemind-2)

Development rows and this track's own rows, SUMO only. Gate counts and movement are side by side. "Against v12" is the same row and seed under expert v12: negative seconds are sooner.

- **Charged:** 205.2 s and 555,372 decisions, 206 episodes on 16 workers (complete).

## rule:expert-v12

**v15-development** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

**v15-development: v05-validation-i110-merge** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

## rule:hivemind-v04

**hivemind-p1** (56 rows)

- Gates passed: option 1 49 (v12 52; lost rows [64, 79, 89]), approved rule 49 (v12 52; lost rows [64, 79, 89]), v15 rules 48 (v12 51; lost rows [64, 79, 89]), recorded 48 (v12 51; lost rows [64, 79, 89]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 16 of 56. Over those rows: 62 merging cars finished their merges -36.8 s in all, our cars spent +3.5 s below 5 m/s before merging, and made their last decisions +10.6 s in all.
- Calls: 186 asked, 22 confirmed, 4 done, 161 declined, 0 ended by the helper, 5 timed out, 10 cancelled, 0 not worth it.
- Who paid, over 22 measured calls: helpers 19.21 s, the cars behind them -0.07 s (5 of them background cars, 0.04 s); hardest braking -1.0 m/s² by a helper and -0.827 m/s² behind one.

**v15-development** (55 rows)

- Gates passed: option 1 54 (v12 54), approved rule 54 (v12 54), v15 rules 53 (v12 53), recorded 48 (v12 48).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 55. Over those rows: 25 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: A1-adams-16of16** (2 rows)

- Gates passed: option 1 2 (v12 2), approved rule 2 (v12 2), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 2. Over those rows: 4 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 10 asked, 0 confirmed, 0 done, 10 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: A1-pasadena-16of16** (2 rows)

- Gates passed: option 1 2 (v12 2), approved rule 2 (v12 2), v15 rules 1 (v12 1), recorded 1 (v12 1).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 2. Over those rows: 4 merging cars finished their merges +0.8 s in all, our cars spent +0.5 s below 5 m/s before merging, and made their last decisions +1.4 s in all.
- Calls: 10 asked, 1 confirmed, 0 done, 9 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.01 s, the cars behind them -0.01 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and 0.0 m/s² behind one.

**hivemind-p1: A2-adams-12of16** (2 rows)

- Gates passed: option 1 2 (v12 2), approved rule 2 (v12 2), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 2. Over those rows: 3 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 5 asked, 0 confirmed, 0 done, 5 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: A2-adams-4of16** (2 rows)

- Gates passed: option 1 2 (v12 2), approved rule 2 (v12 2), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 2. Over those rows: 2 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 4 asked, 0 confirmed, 0 done, 4 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: A2-adams-8of16** (2 rows)

- Gates passed: option 1 2 (v12 2), approved rule 2 (v12 2), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 2. Over those rows: 2 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 5 asked, 0 confirmed, 0 done, 5 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: A2-pasadena-12of16** (2 rows)

- Gates passed: option 1 2 (v12 2), approved rule 2 (v12 2), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 2. Over those rows: 3 merging cars finished their merges +0.9 s in all, our cars spent +0.6 s below 5 m/s before merging, and made their last decisions +1.7 s in all.
- Calls: 5 asked, 1 confirmed, 0 done, 4 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.01 s, the cars behind them -0.01 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and 0.0 m/s² behind one.

**hivemind-p1: A2-pasadena-4of16** (2 rows)

- Gates passed: option 1 2 (v12 2), approved rule 2 (v12 2), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 2. Over those rows: 2 merging cars finished their merges +0.2 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.8 s in all.
- Calls: 4 asked, 1 confirmed, 0 done, 3 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.01 s, the cars behind them 0.01 s (1 of them background cars, 0.01 s); hardest braking -1.0 m/s² by a helper and -0.792 m/s² behind one.

**hivemind-p1: A2-pasadena-8of16** (2 rows)

- Gates passed: option 1 2 (v12 2), approved rule 2 (v12 2), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 2. Over those rows: 2 merging cars finished their merges +0.9 s in all, our cars spent +0.6 s below 5 m/s before merging, and made their last decisions +1.6 s in all.
- Calls: 5 asked, 1 confirmed, 0 done, 4 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.01 s, the cars behind them 0.01 s (1 of them background cars, 0.01 s); hardest braking -1.0 m/s² by a helper and -0.792 m/s² behind one.

**hivemind-p1: C1-i110-8of16-loss-10** (5 rows)

- Gates passed: option 1 3 (v12 4; lost rows [64]), approved rule 3 (v12 4; lost rows [64]), v15 rules 3 (v12 4; lost rows [64]), recorded 3 (v12 4; lost rows [64]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 3 of 5. Over those rows: 5 merging cars finished their merges -22.9 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions -4.3 s in all.
- Calls: 18 asked, 4 confirmed, 1 done, 14 declined, 0 ended by the helper, 3 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 4 measured calls: helpers 7.42 s, the cars behind them 0.05 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -0.827 m/s² behind one.

**hivemind-p1: C1-i110-8of16-loss-30-late-300ms** (5 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 4 (v12 4), recorded 4 (v12 4).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 5. Over those rows: 5 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 36 asked, 0 confirmed, 0 done, 36 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: C1-pasadena-8of16-loss-10** (5 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 5. Over those rows: 5 merging cars finished their merges +0.9 s in all, our cars spent +0.6 s below 5 m/s before merging, and made their last decisions +1.6 s in all.
- Calls: 8 asked, 1 confirmed, 0 done, 6 declined, 0 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.01 s, the cars behind them 0.01 s (1 of them background cars, 0.01 s); hardest braking -1.0 m/s² by a helper and -0.792 m/s² behind one.

**hivemind-p1: C1-pasadena-8of16-loss-30-late-300ms** (5 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 5. Over those rows: 5 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 7 asked, 0 confirmed, 0 done, 7 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: C2-i110-8of16-helper-goes-silent** (5 rows)

- Gates passed: option 1 3 (v12 4; lost rows [79]), approved rule 3 (v12 4; lost rows [79]), v15 rules 3 (v12 4; lost rows [79]), recorded 3 (v12 4; lost rows [79]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 3 of 5. Over those rows: 5 merging cars finished their merges -1.6 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +4.2 s in all.
- Calls: 32 asked, 5 confirmed, 1 done, 27 declined, 0 ended by the helper, 1 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 5 measured calls: helpers 2.39 s, the cars behind them -0.05 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and 0.0 m/s² behind one.

**hivemind-p1: C2-pasadena-8of16-helper-goes-silent** (5 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 5. Over those rows: 5 merging cars finished their merges +0.9 s in all, our cars spent +0.6 s below 5 m/s before merging, and made their last decisions +1.6 s in all.
- Calls: 8 asked, 1 confirmed, 0 done, 6 declined, 0 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.01 s, the cars behind them 0.01 s (1 of them background cars, 0.01 s); hardest braking -1.0 m/s² by a helper and -0.792 m/s² behind one.

**hivemind-p1: C3-i110-8of16-no-messages-3s** (5 rows)

- Gates passed: option 1 3 (v12 4; lost rows [89]), approved rule 3 (v12 4; lost rows [89]), v15 rules 3 (v12 4; lost rows [89]), recorded 3 (v12 4; lost rows [89]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 3 of 5. Over those rows: 5 merging cars finished their merges -17.8 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.4 s in all.
- Calls: 21 asked, 6 confirmed, 2 done, 15 declined, 0 ended by the helper, 1 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 6 measured calls: helpers 9.35 s, the cars behind them -0.09 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -0.82 m/s² behind one.

**hivemind-p1: C3-pasadena-8of16-no-messages-3s** (5 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 5. Over those rows: 5 merging cars finished their merges +0.9 s in all, our cars spent +0.6 s below 5 m/s before merging, and made their last decisions +1.6 s in all.
- Calls: 8 asked, 1 confirmed, 0 done, 6 declined, 0 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.01 s, the cars behind them 0.01 s (1 of them background cars, 0.01 s); hardest braking -1.0 m/s² by a helper and -0.792 m/s² behind one.

**v15-development: ramp-eval-train-2-lane-ramp120-ramp-started** (5 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 4 (v12 4).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 5. Over those rows: 5 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: ramp-eval-validation-2-lane-ramp180-ramp-started** (5 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 5. Over those rows: 5 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: ramp-eval-validation-4-lane-ramp180-ramp-started** (5 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 4 (v12 4).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 5. Over those rows: 5 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: v02-development-60mph-cruise** (5 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 5. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: v05-val-0-cruise** (5 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 5. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: v05-val-0-passing** (5 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 5. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: v05-validation-i110-following** (5 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 5. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: v12-val-la-nb-pasadena-model-following-8of16-dense** (5 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 5. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: v12-val-la-nb-pasadena-model-merge-focused-1of16-medium** (5 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 5. Over those rows: 5 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: v12-val-la-sb-adams-model-merge-focused-1of16-medium** (5 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 5. Over those rows: 5 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: v12-val-la-sb-adams-model-passing-4of16-medium** (5 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 5. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

## rule:hivemind-v04-150m

**hivemind-p1** (22 rows)

- Gates passed: option 1 18 (v12 19; lost rows [44]), approved rule 18 (v12 19; lost rows [44]), v15 rules 18 (v12 19; lost rows [44]), recorded 18 (v12 19; lost rows [44]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 10 of 22. Over those rows: 26 merging cars finished their merges -68.6 s in all, our cars spent -8.6 s below 5 m/s before merging, and made their last decisions +13.0 s in all.
- Calls: 65 asked, 18 confirmed, 7 done, 45 declined, 3 ended by the helper, 8 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 18 measured calls: helpers 17.95 s, the cars behind them 2.84 s (2 of them background cars, -0.48 s); hardest braking -1.0 m/s² by a helper and -1.0 m/s² behind one.

**hivemind-p1: A2-adams-12of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 3. Over those rows: 3 merging cars finished their merges -13.8 s in all, our cars spent -16.1 s below 5 m/s before merging, and made their last decisions -1.3 s in all.
- Calls: 6 asked, 1 confirmed, 1 done, 5 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.41 s, the cars behind them -0.26 s (1 of them background cars, -0.26 s); hardest braking -1.0 m/s² by a helper and -0.27 m/s² behind one.

**hivemind-p1: A2-adams-8of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 3. Over those rows: 3 merging cars finished their merges -14.3 s in all, our cars spent -16.6 s below 5 m/s before merging, and made their last decisions -7.2 s in all.
- Calls: 3 asked, 1 confirmed, 1 done, 2 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.41 s, the cars behind them -0.22 s (1 of them background cars, -0.22 s); hardest braking -1.0 m/s² by a helper and -0.208 m/s² behind one.

**hivemind-p1: A2-pasadena-12of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 3. Over those rows: 3 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 5 asked, 0 confirmed, 0 done, 4 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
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

## rule:hivemind-v04-nearest

**hivemind-p1** (22 rows)

- Gates passed: option 1 18 (v12 19; lost rows [44]), approved rule 18 (v12 19; lost rows [44]), v15 rules 18 (v12 19; lost rows [44]), recorded 18 (v12 19; lost rows [44]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 7 of 22. Over those rows: 26 merging cars finished their merges -51.6 s in all, our cars spent -27.5 s below 5 m/s before merging, and made their last decisions -7.8 s in all.
- Calls: 108 asked, 7 confirmed, 3 done, 99 declined, 2 ended by the helper, 2 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 7 measured calls: helpers 8.07 s, the cars behind them -0.17 s (2 of them background cars, -0.48 s); hardest braking -1.0 m/s² by a helper and -1.162 m/s² behind one.

**hivemind-p1: A2-adams-12of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 3. Over those rows: 3 merging cars finished their merges -13.8 s in all, our cars spent -16.1 s below 5 m/s before merging, and made their last decisions -1.3 s in all.
- Calls: 6 asked, 1 confirmed, 1 done, 5 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.41 s, the cars behind them -0.26 s (1 of them background cars, -0.26 s); hardest braking -1.0 m/s² by a helper and -0.27 m/s² behind one.

**hivemind-p1: A2-adams-8of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 3. Over those rows: 3 merging cars finished their merges -14.3 s in all, our cars spent -16.6 s below 5 m/s before merging, and made their last decisions -7.2 s in all.
- Calls: 3 asked, 1 confirmed, 1 done, 2 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 1 measured calls: helpers 0.41 s, the cars behind them -0.22 s (1 of them background cars, -0.22 s); hardest braking -1.0 m/s² by a helper and -0.208 m/s² behind one.

**hivemind-p1: A2-pasadena-12of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 3. Over those rows: 3 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 5 asked, 0 confirmed, 0 done, 4 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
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
- Rows whose driving differs from v12's: 2 of 5. Over those rows: 9 merging cars finished their merges -0.6 s in all, our cars spent +5.2 s below 5 m/s before merging, and made their last decisions +6.3 s in all.
- Calls: 68 asked, 2 confirmed, 0 done, 66 declined, 2 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 2 measured calls: helpers 2.04 s, the cars behind them 0.26 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.162 m/s² behind one.

**hivemind-p1: A5-i110-8of16** (5 rows)

- Gates passed: option 1 3 (v12 4; lost rows [44]), approved rule 3 (v12 4; lost rows [44]), v15 rules 3 (v12 4; lost rows [44]), recorded 3 (v12 4; lost rows [44]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 3 of 5. Over those rows: 5 merging cars finished their merges -22.9 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions -5.6 s in all.
- Calls: 23 asked, 3 confirmed, 1 done, 20 declined, 0 ended by the helper, 2 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 3 measured calls: helpers 5.21 s, the cars behind them 0.05 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -0.82 m/s² behind one.

## rule:hivemind-v04-notice

**hivemind-p1** (34 rows)

- Gates passed: option 1 30 (v12 30), approved rule 29 (v12 29), v15 rules 29 (v12 29), recorded 29 (v12 29).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 3 of 34. Over those rows: 42 merging cars finished their merges -13.7 s in all, our cars spent -20.0 s below 5 m/s before merging, and made their last decisions -6.9 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development** (15 rows)

- Gates passed: option 1 13 (v12 12; gained rows [8]), approved rule 13 (v12 12; gained rows [8]), v15 rules 13 (v12 12; gained rows [8]), recorded 12 (v12 11; gained rows [8]).
- Safety events: cut_ins 1 (v12: cut_ins 2).
- Rows whose driving differs from v12's: 5 of 15. Over those rows: 21 merging cars finished their merges -53.5 s in all, our cars spent -52.1 s below 5 m/s before merging, and made their last decisions -48.4 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: A1-adams-16of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 2 (v12 2), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 3. Over those rows: 5 merging cars finished their merges +0.5 s in all, our cars spent +0.8 s below 5 m/s before merging, and made their last decisions +1.3 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: A1-pasadena-16of16** (3 rows)

- Gates passed: option 1 2 (v12 2), approved rule 2 (v12 2), v15 rules 2 (v12 2), recorded 2 (v12 2).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 3. Over those rows: 5 merging cars finished their merges -14.2 s in all, our cars spent -20.8 s below 5 m/s before merging, and made their last decisions -8.2 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: A2-adams-12of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 3. Over those rows: 3 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: A2-adams-4of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 3. Over those rows: 3 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: A2-adams-8of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 3. Over those rows: 3 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: A2-pasadena-12of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 3. Over those rows: 3 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: A2-pasadena-4of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 3. Over those rows: 3 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: A2-pasadena-8of16** (3 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 3. Over those rows: 3 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: A5-i110-16of16** (5 rows)

- Gates passed: option 1 3 (v12 3), approved rule 3 (v12 3), v15 rules 3 (v12 3), recorded 3 (v12 3).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 5. Over those rows: 9 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**hivemind-p1: A5-i110-8of16** (5 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 4 (v12 4), recorded 4 (v12 4).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 5. Over those rows: 5 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: v05-validation-i110-merge** (5 rows)

- Gates passed: option 1 4 (v12 4), approved rule 4 (v12 4), v15 rules 4 (v12 4), recorded 3 (v12 3).
- Safety events: cut_ins 1 (v12: cut_ins 1).
- Rows whose driving differs from v12's: 0 of 5. Over those rows: 7 merging cars finished their merges +0.0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: v12-val-la-nb-pasadena-model-merge-8of16-medium** (5 rows)

- Gates passed: option 1 4 (v12 3; gained rows [8]), approved rule 4 (v12 3; gained rows [8]), v15 rules 4 (v12 3; gained rows [8]), recorded 4 (v12 3; gained rows [8]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 3 of 5. Over those rows: 7 merging cars finished their merges -35.7 s in all, our cars spent -36.6 s below 5 m/s before merging, and made their last decisions -34.5 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: v12-val-la-sb-adams-model-merge-8of16-medium** (5 rows)

- Gates passed: option 1 5 (v12 5), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: none (v12: cut_ins 1).
- Rows whose driving differs from v12's: 2 of 5. Over those rows: 7 merging cars finished their merges -17.8 s in all, our cars spent -15.5 s below 5 m/s before merging, and made their last decisions -13.9 s in all.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

