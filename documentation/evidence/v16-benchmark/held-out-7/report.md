# v16 benchmark step held-out-7: rule:expert-v12 on v16-held-out-7

- Re-baselined: **189 of 210**; recorded gates: 164.
- Events: {'cut_ins': 5}.
- Graded with decision v16-7 option 1: v15's rules plus plan v16's queued-rear rule at up to 5 m/s and the Adams unreachable-pass waiver (experiments/v16_regrade.py). v15's rules alone: 180 of 210 (option 1 gains [38, 92, 94, 97, 122, 134, 204, 206, 209], loses none); the approved rule alone (3 m/s, no waiver): 185 of 210 (option 1 gains [92, 97, 122, 209], loses none); passing waived on [97, 209].
- Charge: {'status': 'complete', 'charged_seconds': 177.079000000027, 'decisions': 407658, 'evaluation_episodes': 212, 'workers': 16}.

| Row | Case | Failures | Failing cars |
|---|---|---|---|
| 0 | v05-validation-i110-merge | rolling_merge_quality | agent_5 match 1.0, neighbour -3.21 (x4) |
| 8 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.82, neighbour 0.01 (x0) |
| 10 | v12-val-la-nb-pasadena-model-merge-focused-1of16-medium | per_car_route_comfort_or_control, rolling_merge_quality | agent_0 match 0.783, neighbour -0.02 (x0) |
| 28 | v05-validation-i110-merge | stable_merge, rolling_merge_quality | agent_0 match 1.0, neighbour -4.5 (x4) |
| 36 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.827, neighbour -2.8 (x0); agent_5 match 0.892, neighbour -0.14 (x0) |
| 42 | v05-validation-i110-merge | rolling_merge_quality | agent_0 match 0.744, neighbour -2.8 (x0) |
| 50 | v12-val-la-nb-pasadena-model-merge-8of16-medium | per_car_route_comfort_or_control, rolling_merge_quality | agent_0 match 0.228, neighbour 0.03 (x0) |
| 51 | v12-val-la-sb-adams-model-merge-8of16-medium | rolling_merge_quality | agent_6 match 0.737, neighbour 0.02 (x0) |
| 56 | v05-validation-i110-merge | rolling_merge_quality | agent_0 match 1.0, neighbour -3.91 (x2) |
| 69 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 70 | v05-validation-i110-merge | rolling_merge_quality | agent_6 match 0.762, neighbour -1.94 (x0) |
| 93 | v12-val-la-sb-adams-model-merge-8of16-medium | rolling_merge_quality | agent_2 match 0.708, neighbour 0.02 (x0) |
| 95 | v12-val-la-sb-adams-model-merge-focused-1of16-medium | rolling_merge_quality | agent_0 match 0.851, neighbour -2.47 (x0) |
| 111 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 116 | ramp-eval-train-2-lane-ramp120-ramp-started | rolling_merge_quality | agent_0 match 1.0, neighbour -4.5 (x8) |
| 120 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_7 match 0.727, neighbour 0.01 (x0) |
| 153 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 154 | v05-validation-i110-merge | rolling_merge_quality | agent_0 match 0.914, neighbour -4.5 (x4) |
| 162 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.894, neighbour -0.0 (x0) |
| 167 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 181 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
