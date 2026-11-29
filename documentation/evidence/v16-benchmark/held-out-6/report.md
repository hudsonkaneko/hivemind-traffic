# v16 benchmark step held-out-6: rule:expert-v11 on v16-held-out-6

- Re-baselined: **188 of 210**; recorded gates: 158.
- Events: {'cut_ins': 6, 'override_episodes': 1, 'stops': 1}.
- Graded with decision v16-7 option 1: v15's rules plus plan v16's queued-rear rule at up to 5 m/s and the Adams unreachable-pass waiver (experiments/v16_regrade.py). v15's rules alone: 181 of 210 (option 1 gains [8, 10, 22, 24, 38, 66, 209], loses none); the approved rule alone (3 m/s, no waiver): 187 of 210 (option 1 gains [209], loses none); passing waived on [209].
- Charge: {'status': 'complete', 'charged_seconds': 182.85999999998603, 'decisions': 412001, 'evaluation_episodes': 212, 'workers': 16}.

| Row | Case | Failures | Failing cars |
|---|---|---|---|
| 4 | ramp-eval-train-2-lane-ramp120-ramp-started | rolling_merge_quality | agent_0 match 0.803, neighbour -2.25 (x0) |
| 13 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 42 | v05-validation-i110-merge | rolling_merge_quality | agent_0 match 0.855, neighbour -1.5 (x0); agent_6 match 0.871, neighbour -4.5 (x9); agent_7 match 0.963, neighbour -4.5 (x4) |
| 50 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 1.0, neighbour -4.4 (x12); agent_6 match 0.925, neighbour -4.5 (x1); agent_7 match 0.938, neighbour -4.5 (x1) |
| 51 | v12-val-la-sb-adams-model-merge-8of16-medium | rolling_merge_quality | agent_6 match 0.925, neighbour -4.5 (x1); agent_7 match 1.0, neighbour -4.5 (x1) |
| 55 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 91 | ramp-eval-validation-4-lane-ramp180-ramp-started | rolling_merge_quality | agent_0 match 1.0, neighbour -4.5 (x6) |
| 92 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.82, neighbour -0.19 (x0) |
| 98 | v05-validation-i110-merge | rolling_merge_quality | agent_0 match 0.843, neighbour -2.8 (x0); agent_5 match 1.0, neighbour -4.5 (x1) |
| 106 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.895, neighbour -0.26 (x0) |
| 111 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 112 | v05-validation-i110-merge | rolling_merge_quality | agent_0 match 0.721, neighbour -4.5 (x1) |
| 118 | ramp-eval-validation-2-lane-ramp180-ramp-started | rolling_merge_quality | agent_0 match 1.0, neighbour -4.19 (x1) |
| 134 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.877, neighbour -0.19 (x0) |
| 136 | v12-val-la-nb-pasadena-model-merge-focused-1of16-medium | rolling_merge_quality | agent_0 match 0.54, neighbour -0.65 (x0) |
| 139 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 153 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 154 | v05-validation-i110-merge | rolling_merge_quality | agent_2 match 0.553, neighbour -1.99 (x0) |
| 162 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_1 match 0.856, neighbour -0.49 (x0) |
| 176 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.719, neighbour -0.02 (x0) |
| 178 | v12-val-la-nb-pasadena-model-merge-focused-1of16-medium | rolling_merge_quality | agent_0 match 0.795, neighbour -0.51 (x0) |
| 195 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
