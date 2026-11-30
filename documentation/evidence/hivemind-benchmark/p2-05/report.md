# Hive-mind benchmark step p2-05 (ledger phase hivemind-2)

Development rows and this track's own rows, SUMO only. Gate counts and movement are side by side. "Against v12" is the same row and seed under expert v12: negative seconds are sooner.

- **Charged:** 72.3 s and 176,673 decisions, 42 episodes on 16 workers (complete).

## rule:expert-v12

**v15-development** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

**v15-development: v05-validation-i110-merge** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

## rule:hivemind-v04-gap06

**v15-development** (30 rows)

- Gates passed: option 1 0 (v12 27; lost rows [0, 3, 5, 9, 12, 17, 19, 23, 26, 28, 31, 33, 36, 37, 40, 42, 45, 47, 50, 51, 54, 56, 59, 61, 64, 65, 68]), approved rule 0 (v12 27; lost rows [0, 3, 5, 9, 12, 17, 19, 23, 26, 28, 31, 33, 36, 37, 40, 42, 45, 47, 50, 51, 54, 56, 59, 61, 64, 65, 68]), v15 rules 0 (v12 27; lost rows [0, 3, 5, 9, 12, 17, 19, 23, 26, 28, 31, 33, 36, 37, 40, 42, 45, 47, 50, 51, 54, 56, 59, 61, 64, 65, 68]), recorded 0 (v12 26; lost rows [3, 5, 9, 12, 17, 19, 23, 26, 28, 31, 33, 36, 37, 40, 42, 45, 47, 50, 51, 54, 56, 59, 61, 64, 65, 68]).
- Safety events: free_road_stops 1, override_episodes 1, stops 1 (v12: cut_ins 2).
- Rows whose driving differs from v12's: 30 of 30. Over those rows: 21 merging cars finished their merges -73.7 s in all, our cars spent -17.2 s below 5 m/s before merging, and made their last decisions +139.5 s in all.
- Close following: 1254.3 car-seconds under 1 s behind one of ours (mean headway 0.795 s; lowest 0.694 s, 6.518 m). Lowest margin over the braking arithmetic's smallest gap: 3.603 m (0.926 m with the longer delay of a silent leader). Behind a human driver: lowest headway 1.388 s, lowest time to collision 4.782 s. Decisions: 39298 at the short gap, 194 reopening behind a silent leader, 36947 easing off for the car behind, 0 in the braking test.
- With decision H-3's following check in place of today's 1.5 s and 3 s: option 1 21, approved rule 21, v15 rules 21, recorded 21; 181 of 182 cars pass the check.
- Calls: 21 asked, 8 confirmed, 4 done, 13 declined, 0 ended by the helper, 3 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 7 measured calls: helpers 6.17 s, the cars behind them -2.48 s (3 of them background cars, 0.08 s); hardest braking -1.0 m/s² by a helper and -1.006 m/s² behind one.

**v15-development: v02-development-60mph-cruise** (5 rows)

- Gates passed: option 1 0 (v12 5; lost rows [5, 19, 33, 47, 61]), approved rule 0 (v12 5; lost rows [5, 19, 33, 47, 61]), v15 rules 0 (v12 5; lost rows [5, 19, 33, 47, 61]), recorded 0 (v12 5; lost rows [5, 19, 33, 47, 61]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 5 of 5. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +58.7 s in all.
- Close following: 779.1 car-seconds under 1 s behind one of ours (mean headway 0.749 s; lowest 0.694 s, 18.611 m). Lowest margin over the braking arithmetic's smallest gap: 8.056 m (2.695 m with the longer delay of a silent leader). Behind a human driver: lowest headway None s, lowest time to collision None s. Decisions: 12485 at the short gap, 118 reopening behind a silent leader, 11641 easing off for the car behind, 0 in the braking test.
- With decision H-3's following check in place of today's 1.5 s and 3 s: option 1 4, approved rule 4, v15 rules 4, recorded 4; 15 of 15 cars pass the check.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: v05-validation-i110-following** (5 rows)

- Gates passed: option 1 0 (v12 5; lost rows [3, 17, 31, 45, 59]), approved rule 0 (v12 5; lost rows [3, 17, 31, 45, 59]), v15 rules 0 (v12 5; lost rows [3, 17, 31, 45, 59]), recorded 0 (v12 5; lost rows [3, 17, 31, 45, 59]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 5 of 5. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +20.1 s in all.
- Close following: 180.0 car-seconds under 1 s behind one of ours (mean headway 0.87 s; lowest 0.754 s, 11.827 m). Lowest margin over the braking arithmetic's smallest gap: 4.588 m (1.636 m with the longer delay of a silent leader). Behind a human driver: lowest headway 1.917 s, lowest time to collision 15.195 s. Decisions: 5870 at the short gap, 15 reopening behind a silent leader, 5776 easing off for the car behind, 0 in the braking test.
- With decision H-3's following check in place of today's 1.5 s and 3 s: option 1 5, approved rule 5, v15 rules 5, recorded 5; 34 of 34 cars pass the check.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: v05-validation-i110-merge** (5 rows)

- Gates passed: option 1 0 (v12 4; lost rows [0, 28, 42, 56]), approved rule 0 (v12 4; lost rows [0, 28, 42, 56]), v15 rules 0 (v12 4; lost rows [0, 28, 42, 56]), recorded 0 (v12 3; lost rows [28, 42, 56]).
- Safety events: none (v12: cut_ins 1).
- Rows whose driving differs from v12's: 5 of 5. Over those rows: 7 merging cars finished their merges -61.5 s in all, our cars spent -25.8 s below 5 m/s before merging, and made their last decisions +24.8 s in all.
- Close following: 140.0 car-seconds under 1 s behind one of ours (mean headway 0.86 s; lowest 0.76 s, 12.817 m). Lowest margin over the braking arithmetic's smallest gap: 4.594 m (1.619 m with the longer delay of a silent leader). Behind a human driver: lowest headway 1.388 s, lowest time to collision 10.625 s. Decisions: 6010 at the short gap, 15 reopening behind a silent leader, 5814 easing off for the car behind, 0 in the braking test.
- With decision H-3's following check in place of today's 1.5 s and 3 s: option 1 3, approved rule 3, v15 rules 3, recorded 3; 32 of 33 cars pass the check.
- Calls: 18 asked, 7 confirmed, 4 done, 11 declined, 0 ended by the helper, 3 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 7 measured calls: helpers 6.17 s, the cars behind them -2.48 s (3 of them background cars, 0.08 s); hardest braking -1.0 m/s² by a helper and -1.006 m/s² behind one.

**v15-development: v12-val-la-nb-pasadena-model-following-8of16-dense** (5 rows)

- Gates passed: option 1 0 (v12 5; lost rows [12, 26, 40, 54, 68]), approved rule 0 (v12 5; lost rows [12, 26, 40, 54, 68]), v15 rules 0 (v12 5; lost rows [12, 26, 40, 54, 68]), recorded 0 (v12 5; lost rows [12, 26, 40, 54, 68]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 5 of 5. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +1.1 s in all.
- Close following: 48.8 car-seconds under 1 s behind one of ours (mean headway 0.907 s; lowest 0.801 s, 18.211 m). Lowest margin over the braking arithmetic's smallest gap: 6.013 m (1.1 m with the longer delay of a silent leader). Behind a human driver: lowest headway 1.919 s, lowest time to collision 9.933 s. Decisions: 4256 at the short gap, 14 reopening behind a silent leader, 4075 easing off for the car behind, 0 in the braking test.
- With decision H-3's following check in place of today's 1.5 s and 3 s: option 1 5, approved rule 5, v15 rules 5, recorded 5; 37 of 37 cars pass the check.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: v12-val-la-nb-pasadena-model-merge-8of16-medium** (5 rows)

- Gates passed: option 1 0 (v12 3; lost rows [36, 50, 64]), approved rule 0 (v12 3; lost rows [36, 50, 64]), v15 rules 0 (v12 3; lost rows [36, 50, 64]), recorded 0 (v12 3; lost rows [36, 50, 64]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 5 of 5. Over those rows: 7 merging cars finished their merges -0.2 s in all, our cars spent +24.1 s below 5 m/s before merging, and made their last decisions +27.2 s in all.
- Close following: 47.5 car-seconds under 1 s behind one of ours (mean headway 0.875 s; lowest 0.774 s, 11.034 m). Lowest margin over the braking arithmetic's smallest gap: 5.883 m (0.926 m with the longer delay of a silent leader). Behind a human driver: lowest headway 1.898 s, lowest time to collision 20.072 s. Decisions: 5163 at the short gap, 16 reopening behind a silent leader, 4559 easing off for the car behind, 0 in the braking test.
- With decision H-3's following check in place of today's 1.5 s and 3 s: option 1 2, approved rule 2, v15 rules 2, recorded 2; 32 of 32 cars pass the check.
- Calls: 3 asked, 1 confirmed, 0 done, 2 declined, 0 ended by the helper, 0 timed out, 1 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: v12-val-la-sb-adams-model-merge-8of16-medium** (5 rows)

- Gates passed: option 1 0 (v12 5; lost rows [9, 23, 37, 51, 65]), approved rule 0 (v12 5; lost rows [9, 23, 37, 51, 65]), v15 rules 0 (v12 5; lost rows [9, 23, 37, 51, 65]), recorded 0 (v12 5; lost rows [9, 23, 37, 51, 65]).
- Safety events: free_road_stops 1, override_episodes 1, stops 1 (v12: cut_ins 1).
- Rows whose driving differs from v12's: 5 of 5. Over those rows: 7 merging cars finished their merges -12.0 s in all, our cars spent -15.5 s below 5 m/s before merging, and made their last decisions +7.6 s in all.
- Close following: 58.9 car-seconds under 1 s behind one of ours (mean headway 0.863 s; lowest 0.741 s, 6.518 m). Lowest margin over the braking arithmetic's smallest gap: 3.603 m (3.122 m with the longer delay of a silent leader). Behind a human driver: lowest headway 1.966 s, lowest time to collision 4.782 s. Decisions: 5514 at the short gap, 16 reopening behind a silent leader, 5082 easing off for the car behind, 0 in the braking test.
- With decision H-3's following check in place of today's 1.5 s and 3 s: option 1 2, approved rule 2, v15 rules 2, recorded 2; 31 of 31 cars pass the check.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

## rule:hivemind-v04-gap06-brake

**v15-development** (5 rows)

- Gates passed: option 1 0 (v12 5; lost rows [5, 19, 33, 47, 61]), approved rule 0 (v12 5; lost rows [5, 19, 33, 47, 61]), v15 rules 0 (v12 5; lost rows [5, 19, 33, 47, 61]), recorded 0 (v12 5; lost rows [5, 19, 33, 47, 61]).
- Safety events: override_episodes 2 (v12: none).
- Rows whose driving differs from v12's: 5 of 5. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +156.8 s in all.
- Close following: 813.7 car-seconds under 1 s behind one of ours (mean headway 0.769 s; lowest 0.695 s, 12.601 m). Lowest margin over the braking arithmetic's smallest gap: -0.002 m (-4.884 m with the longer delay of a silent leader). Behind a human driver: lowest headway None s, lowest time to collision None s. Decisions: 12973 at the short gap, 121 reopening behind a silent leader, 12131 easing off for the car behind, 420 in the braking test.
- With decision H-3's following check in place of today's 1.5 s and 3 s: option 1 0, approved rule 0, v15 rules 0, recorded 0; 2 of 15 cars pass the check.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: v02-development-60mph-cruise** (5 rows)

- Gates passed: option 1 0 (v12 5; lost rows [5, 19, 33, 47, 61]), approved rule 0 (v12 5; lost rows [5, 19, 33, 47, 61]), v15 rules 0 (v12 5; lost rows [5, 19, 33, 47, 61]), recorded 0 (v12 5; lost rows [5, 19, 33, 47, 61]).
- Safety events: override_episodes 2 (v12: none).
- Rows whose driving differs from v12's: 5 of 5. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +156.8 s in all.
- Close following: 813.7 car-seconds under 1 s behind one of ours (mean headway 0.769 s; lowest 0.695 s, 12.601 m). Lowest margin over the braking arithmetic's smallest gap: -0.002 m (-4.884 m with the longer delay of a silent leader). Behind a human driver: lowest headway None s, lowest time to collision None s. Decisions: 12973 at the short gap, 121 reopening behind a silent leader, 12131 easing off for the car behind, 420 in the braking test.
- With decision H-3's following check in place of today's 1.5 s and 3 s: option 1 0, approved rule 0, v15 rules 0, recorded 0; 2 of 15 cars pass the check.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

## rule:hivemind-v04-gap06-brake-loss

**v15-development** (5 rows)

- Gates passed: option 1 0 (v12 5; lost rows [5, 19, 33, 47, 61]), approved rule 0 (v12 5; lost rows [5, 19, 33, 47, 61]), v15 rules 0 (v12 5; lost rows [5, 19, 33, 47, 61]), recorded 0 (v12 5; lost rows [5, 19, 33, 47, 61]).
- Safety events: override_episodes 3 (v12: none).
- Rows whose driving differs from v12's: 5 of 5. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +193.8 s in all.
- Close following: 728.2 car-seconds under 1 s behind one of ours (mean headway 0.817 s; lowest 0.716 s, 12.854 m). Lowest margin over the braking arithmetic's smallest gap: -4.83 m (graded with the longer delay of a silent leader: messages are lost on these rows). Behind a human driver: lowest headway None s, lowest time to collision None s. Decisions: 12173 at the short gap, 1102 reopening behind a silent leader, 11392 easing off for the car behind, 420 in the braking test.
- With decision H-3's following check in place of today's 1.5 s and 3 s: option 1 0, approved rule 0, v15 rules 0, recorded 0; 1 of 15 cars pass the check.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

**v15-development: v02-development-60mph-cruise** (5 rows)

- Gates passed: option 1 0 (v12 5; lost rows [5, 19, 33, 47, 61]), approved rule 0 (v12 5; lost rows [5, 19, 33, 47, 61]), v15 rules 0 (v12 5; lost rows [5, 19, 33, 47, 61]), recorded 0 (v12 5; lost rows [5, 19, 33, 47, 61]).
- Safety events: override_episodes 3 (v12: none).
- Rows whose driving differs from v12's: 5 of 5. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +193.8 s in all.
- Close following: 728.2 car-seconds under 1 s behind one of ours (mean headway 0.817 s; lowest 0.716 s, 12.854 m). Lowest margin over the braking arithmetic's smallest gap: -4.83 m (graded with the longer delay of a silent leader: messages are lost on these rows). Behind a human driver: lowest headway None s, lowest time to collision None s. Decisions: 12173 at the short gap, 1102 reopening behind a silent leader, 11392 easing off for the car behind, 420 in the braking test.
- With decision H-3's following check in place of today's 1.5 s and 3 s: option 1 0, approved rule 0, v15 rules 0, recorded 0; 1 of 15 cars pass the check.
- Calls: 0 asked, 0 confirmed, 0 done, 0 declined, 0 ended by the helper, 0 timed out, 0 cancelled, 0 not worth it.
- Who paid, over 0 measured calls: helpers 0 s, the cars behind them 0 s (0 of them background cars, 0 s); hardest braking None m/s² by a helper and None m/s² behind one.

