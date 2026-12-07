# Hive-mind benchmark step lg-02 (ledger phase hivemind-16)

Development rows and this track's own rows, SUMO only. Gate counts and movement are side by side. "Against v12" is the same row and seed under expert v12: negative seconds are sooner.

- **Charged:** 121.8 s and 426,097 decisions, 129 episodes on 16 workers (failed).

## rule:expert-v12

**v15-development** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

**v15-development: v05-validation-i110-merge** (1 rows)

- Gates passed: option 1 1, approved rule 1, v15 rules 1, recorded 1.
- Safety events: cut_ins 1.

## rule:expert-v12-learngo-r1

**la-sections-01** (127 rows)

- Gates passed: option 1 118 (v12 119; gained rows [56, 64]; lost rows [16, 24, 63]), approved rule 114 (v12 113; gained rows [56, 64]; lost rows [63]), v15 rules 105 (v12 102; gained rows [46, 56, 64]), recorded 103 (v12 100; gained rows [46, 56, 64]).
- Safety events: cut_ins 2 (v12: none).
- Rows whose driving differs from v12's: 34 of 127. Over those rows: 193 merging cars finished their merges -100.7 s in all, our cars spent -117.6 s below 5 m/s before merging, and made their last decisions -94.4 s in all.

**la-sections-01: adams-following-8of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 8 (v12 8), recorded 8 (v12 8).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 8. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.

**la-sections-01: adams-merge-12of16** (8 rows)

- Gates passed: option 1 7 (v12 8; lost rows [16]), approved rule 7 (v12 7), v15 rules 7 (v12 7), recorded 7 (v12 7).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 8. Over those rows: 20 merging cars finished their merges +6.4 s in all, our cars spent +2.8 s below 5 m/s before merging, and made their last decisions +6.8 s in all.

**la-sections-01: adams-merge-16of16** (8 rows)

- Gates passed: option 1 6 (v12 7; lost rows [24]), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 8. Over those rows: 24 merging cars finished their merges +3.7 s in all, our cars spent +2.4 s below 5 m/s before merging, and made their last decisions +4.9 s in all.

**la-sections-01: adams-merge-4of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 8 (v12 8), recorded 8 (v12 8).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 8. Over those rows: 9 merging cars finished their merges +0.3 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.1 s in all.

**la-sections-01: adams-merge-8of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 8 (v12 8), recorded 8 (v12 8).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 8. Over those rows: 12 merging cars finished their merges -0.4 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions -0.1 s in all.

**la-sections-01: centre-following-8of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 8 (v12 8), recorded 8 (v12 8).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 8. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.

**la-sections-01: centre-merge-12of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 7 (v12 7), v15 rules 7 (v12 7), recorded 7 (v12 7).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 8. Over those rows: 19 merging cars finished their merges +0.1 s in all, our cars spent +0.1 s below 5 m/s before merging, and made their last decisions +0.1 s in all.

**la-sections-01: centre-merge-16of16** (8 rows)

- Gates passed: option 1 7 (v12 7), approved rule 5 (v12 5), v15 rules 5 (v12 5), recorded 5 (v12 5).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 1 of 8. Over those rows: 23 merging cars finished their merges +0.1 s in all, our cars spent +0.1 s below 5 m/s before merging, and made their last decisions +0.1 s in all.

**la-sections-01: centre-merge-4of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 8 (v12 8), recorded 8 (v12 8).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 8. Over those rows: 9 merging cars finished their merges +0.1 s in all, our cars spent -0.1 s below 5 m/s before merging, and made their last decisions +0.0 s in all.

**la-sections-01: centre-merge-8of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 8 (v12 8), recorded 8 (v12 8).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 2 of 8. Over those rows: 12 merging cars finished their merges +0.1 s in all, our cars spent +0.2 s below 5 m/s before merging, and made their last decisions +0.0 s in all.

**la-sections-01: nwloop-following-8of16** (7 rows)

- Gates passed: option 1 7 (v12 7), approved rule 7 (v12 7), v15 rules 7 (v12 7), recorded 7 (v12 7).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 7. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.

**la-sections-01: pasadena-following-8of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 8 (v12 8), recorded 8 (v12 8).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 0 of 8. Over those rows: 0 merging cars finished their merges +0 s in all, our cars spent +0.0 s below 5 m/s before merging, and made their last decisions +0.0 s in all.

**la-sections-01: pasadena-merge-12of16** (8 rows)

- Gates passed: option 1 5 (v12 5; gained rows [56]; lost rows [63]), approved rule 5 (v12 5; gained rows [56]; lost rows [63]), v15 rules 3 (v12 2; gained rows [56]), recorded 3 (v12 2; gained rows [56]).
- Safety events: cut_ins 1 (v12: none).
- Rows whose driving differs from v12's: 7 of 8. Over those rows: 20 merging cars finished their merges -57.2 s in all, our cars spent -64.5 s below 5 m/s before merging, and made their last decisions -55.6 s in all.

**la-sections-01: pasadena-merge-16of16** (8 rows)

- Gates passed: option 1 6 (v12 5; gained rows [64]), approved rule 6 (v12 5; gained rows [64]), v15 rules 3 (v12 2; gained rows [64]), recorded 3 (v12 2; gained rows [64]).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 6 of 8. Over those rows: 24 merging cars finished their merges -38.9 s in all, our cars spent -43.5 s below 5 m/s before merging, and made their last decisions -37.6 s in all.

**la-sections-01: pasadena-merge-4of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 7 (v12 6; gained rows [46]), recorded 6 (v12 5; gained rows [46]).
- Safety events: cut_ins 1 (v12: none).
- Rows whose driving differs from v12's: 6 of 8. Over those rows: 9 merging cars finished their merges -14.5 s in all, our cars spent -14.2 s below 5 m/s before merging, and made their last decisions -12.8 s in all.

**la-sections-01: pasadena-merge-8of16** (8 rows)

- Gates passed: option 1 8 (v12 8), approved rule 8 (v12 8), v15 rules 5 (v12 5), recorded 4 (v12 4).
- Safety events: none (v12: none).
- Rows whose driving differs from v12's: 3 of 8. Over those rows: 12 merging cars finished their merges -0.5 s in all, our cars spent -0.9 s below 5 m/s before merging, and made their last decisions -0.3 s in all.

