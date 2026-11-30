# Hive-mind benchmark step p3-01 (ledger phase hivemind-3)

Development rows and this track's own rows, SUMO only. Gate counts and movement are side by side. "Against v12" is the same row and seed under expert v12: negative seconds are sooner.

- **Charged:** 265.7 s and 748,849 decisions, 242 episodes on 16 workers (complete).

## rule:expert-v12

**v15-development** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

**v15-development: v05-validation-i110-merge** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

## rule:hivemind-pol-teach

**hivemind-train** (240 rows)

- Gates passed: option 1 184, approved rule 179, v15 rules 166, recorded 162.
- Safety events: cut_ins 9, free_road_stops 2, override_episodes 1, stops 6.
- Choices: 745 times a car could ask (it asked 745; the rules would have asked 745; 0 differ), and 562 times a car could offer (it offered 547; the rules 547; 0 differ).
- Calls: 745 asked, 190 confirmed, 88 done, 539 declined, 20 ended by the helper, 62 timed out, 36 cancelled, 0 not worth it.
- Who paid, over 188 measured calls: helpers 161.14 s, the cars behind them 15.27 s (26 of them background cars, 2.3 s); hardest braking -4.336 m/s² by a helper and -4.5 m/s² behind one.

**hivemind-train: A1-adams-16of16** (20 rows)

- Gates passed: option 1 19, approved rule 17, v15 rules 17, recorded 17.
- Safety events: none.
- Choices: 84 times a car could ask (it asked 84; the rules would have asked 84; 0 differ), and 14 times a car could offer (it offered 14; the rules 14; 0 differ).
- Calls: 84 asked, 6 confirmed, 1 done, 74 declined, 1 ended by the helper, 0 timed out, 8 cancelled, 0 not worth it.
- Who paid, over 6 measured calls: helpers 0.81 s, the cars behind them 0.95 s (0 of them background cars, 0 s); hardest braking -1.983 m/s² by a helper and -1.57 m/s² behind one.

**hivemind-train: A1-pasadena-16of16** (20 rows)

- Gates passed: option 1 10, approved rule 10, v15 rules 6, recorded 5.
- Safety events: none.
- Choices: 84 times a car could ask (it asked 84; the rules would have asked 84; 0 differ), and 13 times a car could offer (it offered 13; the rules 13; 0 differ).
- Calls: 84 asked, 7 confirmed, 0 done, 74 declined, 3 ended by the helper, 0 timed out, 7 cancelled, 0 not worth it.
- Who paid, over 6 measured calls: helpers 0.62 s, the cars behind them 0.45 s (0 of them background cars, 0 s); hardest braking -1.0 m/s² by a helper and -1.255 m/s² behind one.

**hivemind-train: A2-adams-12of16** (20 rows)

- Gates passed: option 1 20, approved rule 19, v15 rules 19, recorded 19.
- Safety events: none.
- Choices: 55 times a car could ask (it asked 55; the rules would have asked 55; 0 differ), and 13 times a car could offer (it offered 13; the rules 13; 0 differ).
- Calls: 55 asked, 7 confirmed, 2 done, 47 declined, 1 ended by the helper, 0 timed out, 5 cancelled, 0 not worth it.
- Who paid, over 7 measured calls: helpers 1.53 s, the cars behind them 0.01 s (2 of them background cars, 0.05 s); hardest braking -2.26 m/s² by a helper and -4.062 m/s² behind one.

**hivemind-train: A2-adams-4of16** (20 rows)

- Gates passed: option 1 17, approved rule 17, v15 rules 17, recorded 17.
- Safety events: stops 2.
- Choices: 17 times a car could ask (it asked 17; the rules would have asked 17; 0 differ), and 10 times a car could offer (it offered 10; the rules 10; 0 differ).
- Calls: 17 asked, 5 confirmed, 3 done, 11 declined, 1 ended by the helper, 0 timed out, 2 cancelled, 0 not worth it.
- Who paid, over 5 measured calls: helpers 4.53 s, the cars behind them 1.07 s (2 of them background cars, 0.21 s); hardest braking -2.26 m/s² by a helper and -4.062 m/s² behind one.

**hivemind-train: A2-adams-8of16** (20 rows)

- Gates passed: option 1 18, approved rule 17, v15 rules 17, recorded 16.
- Safety events: cut_ins 1.
- Choices: 35 times a car could ask (it asked 35; the rules would have asked 35; 0 differ), and 16 times a car could offer (it offered 16; the rules 16; 0 differ).
- Calls: 35 asked, 8 confirmed, 5 done, 26 declined, 1 ended by the helper, 0 timed out, 3 cancelled, 0 not worth it.
- Who paid, over 8 measured calls: helpers 5.32 s, the cars behind them 0.73 s (4 of them background cars, 0.25 s); hardest braking -2.26 m/s² by a helper and -4.5 m/s² behind one.

**hivemind-train: A2-pasadena-12of16** (20 rows)

- Gates passed: option 1 13, approved rule 13, v15 rules 10, recorded 10.
- Safety events: cut_ins 1, free_road_stops 2, override_episodes 1, stops 4.
- Choices: 45 times a car could ask (it asked 45; the rules would have asked 45; 0 differ), and 9 times a car could offer (it offered 9; the rules 9; 0 differ).
- Calls: 45 asked, 5 confirmed, 3 done, 38 declined, 0 ended by the helper, 0 timed out, 4 cancelled, 0 not worth it.
- Who paid, over 5 measured calls: helpers 7.56 s, the cars behind them 4.61 s (0 of them background cars, 0 s); hardest braking -4.336 m/s² by a helper and -3.052 m/s² behind one.

**hivemind-train: A2-pasadena-4of16** (20 rows)

- Gates passed: option 1 18, approved rule 17, v15 rules 15, recorded 15.
- Safety events: cut_ins 1.
- Choices: 17 times a car could ask (it asked 17; the rules would have asked 17; 0 differ), and 9 times a car could offer (it offered 9; the rules 9; 0 differ).
- Calls: 17 asked, 5 confirmed, 4 done, 12 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 5 measured calls: helpers 3.81 s, the cars behind them 0.29 s (2 of them background cars, 0.31 s); hardest braking -4.336 m/s² by a helper and -1.522 m/s² behind one.

**hivemind-train: A2-pasadena-8of16** (20 rows)

- Gates passed: option 1 14, approved rule 14, v15 rules 12, recorded 12.
- Safety events: cut_ins 3.
- Choices: 26 times a car could ask (it asked 26; the rules would have asked 26; 0 differ), and 9 times a car could offer (it offered 9; the rules 9; 0 differ).
- Calls: 26 asked, 5 confirmed, 4 done, 19 declined, 0 ended by the helper, 0 timed out, 3 cancelled, 0 not worth it.
- Who paid, over 5 measured calls: helpers 3.74 s, the cars behind them 0.22 s (1 of them background cars, 0.07 s); hardest braking -4.336 m/s² by a helper and -3.052 m/s² behind one.

**hivemind-train: A5-i110-16of16** (20 rows)

- Gates passed: option 1 15, approved rule 15, v15 rules 15, recorded 15.
- Safety events: none.
- Choices: 164 times a car could ask (it asked 164; the rules would have asked 164; 0 differ), and 239 times a car could offer (it offered 224; the rules 224; 0 differ).
- Calls: 164 asked, 65 confirmed, 32 done, 99 declined, 5 ended by the helper, 28 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 64 measured calls: helpers 58.82 s, the cars behind them 9.29 s (0 of them background cars, 0 s); hardest braking -2.391 m/s² by a helper and -1.86 m/s² behind one.

**hivemind-train: A5-i110-8of16** (20 rows)

- Gates passed: option 1 13, approved rule 13, v15 rules 13, recorded 12.
- Safety events: none.
- Choices: 96 times a car could ask (it asked 96; the rules would have asked 96; 0 differ), and 110 times a car could offer (it offered 110; the rules 110; 0 differ).
- Calls: 96 asked, 36 confirmed, 15 done, 60 declined, 4 ended by the helper, 17 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 36 measured calls: helpers 34.95 s, the cars behind them -1.41 s (7 of them background cars, 0.69 s); hardest braking -1.0 m/s² by a helper and -4.5 m/s² behind one.

**hivemind-train: C1-i110-8of16-loss-10** (20 rows)

- Gates passed: option 1 13, approved rule 13, v15 rules 13, recorded 12.
- Safety events: none.
- Choices: 96 times a car could ask (it asked 96; the rules would have asked 96; 0 differ), and 112 times a car could offer (it offered 112; the rules 112; 0 differ).
- Calls: 96 asked, 36 confirmed, 15 done, 60 declined, 4 ended by the helper, 17 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 36 measured calls: helpers 35.71 s, the cars behind them -1.17 s (7 of them background cars, 0.66 s); hardest braking -1.0 m/s² by a helper and -4.5 m/s² behind one.

**hivemind-train: C1-pasadena-8of16-loss-10** (20 rows)

- Gates passed: option 1 14, approved rule 14, v15 rules 12, recorded 12.
- Safety events: cut_ins 3.
- Choices: 26 times a car could ask (it asked 26; the rules would have asked 26; 0 differ), and 8 times a car could offer (it offered 8; the rules 8; 0 differ).
- Calls: 26 asked, 5 confirmed, 4 done, 19 declined, 0 ended by the helper, 0 timed out, 3 cancelled, 0 not worth it.
- Who paid, over 5 measured calls: helpers 3.74 s, the cars behind them 0.22 s (1 of them background cars, 0.07 s); hardest braking -4.336 m/s² by a helper and -3.052 m/s² behind one.

