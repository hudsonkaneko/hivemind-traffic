# v16 benchmark step held-out-5: rule:expert-v11 on v16-held-out-5

- Re-baselined: **184 of 210**; recorded gates: 166.
- Events: {'cut_ins': 2}.
- Graded with v15's rules plus plan v16's queued-rear rule (experiments/v16_regrade.py). v15's rules alone: 181 of 210; the rule gains [36, 134, 204] and loses none.
- Charge: {'status': 'complete', 'charged_seconds': 191.76599999994505, 'decisions': 406221, 'evaluation_episodes': 212, 'workers': 16}.

| Row | Case | Failures | Failing cars |
|---|---|---|---|
| 4 | ramp-eval-train-2-lane-ramp120-ramp-started | rolling_merge_quality | agent_0 match 1.0, neighbour -4.5 (x5) |
| 7 | ramp-eval-validation-4-lane-ramp180-ramp-started | rolling_merge_quality | agent_0 match 1.0, neighbour -4.08 (x3) |
| 8 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.727, neighbour -0.19 (x0) |
| 13 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 14 | v05-validation-i110-merge | rolling_merge_quality | agent_0 match 0.88, neighbour -4.5 (x13) |
| 22 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.72, neighbour -0.22 (x0) |
| 24 | v12-val-la-nb-pasadena-model-merge-focused-1of16-medium | rolling_merge_quality | agent_0 match 0.714, neighbour -0.37 (x0) |
| 27 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 42 | v05-validation-i110-merge | rolling_merge_quality | agent_0 match 0.886, neighbour -4.5 (x2) |
| 64 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_7 match 0.719, neighbour -1.94 (x0) |
| 69 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 92 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.831, neighbour -0.8 (x0) |
| 97 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 98 | v05-validation-i110-merge | rolling_merge_quality | agent_0 match 0.902, neighbour -4.5 (x5) |
| 120 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.857, neighbour -0.19 (x0) |
| 122 | v12-val-la-nb-pasadena-model-merge-focused-1of16-medium | rolling_merge_quality | agent_0 match 0.745, neighbour -0.05 (x0) |
| 125 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 130 | ramp-eval-train-2-lane-ramp120-ramp-started | rolling_merge_quality | agent_0 match 1.0, neighbour -4.03 (x1) |
| 140 | v05-validation-i110-merge | rolling_merge_quality | agent_7 match 0.87, neighbour -2.4 (x0) |
| 153 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 164 | v12-val-la-nb-pasadena-model-merge-focused-1of16-medium | rolling_merge_quality | agent_0 match 0.242, neighbour 0.0 (x0) |
| 178 | v12-val-la-nb-pasadena-model-merge-focused-1of16-medium | rolling_merge_quality | agent_0 match 0.652, neighbour -0.39 (x0) |
| 181 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 182 | v05-validation-i110-merge | rolling_merge_quality | agent_0 match 1.0, neighbour -4.17 (x1) |
| 195 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 196 | v05-validation-i110-merge | stable_merge, rolling_merge_quality | - |
