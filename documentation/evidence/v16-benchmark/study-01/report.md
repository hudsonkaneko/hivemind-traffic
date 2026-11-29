# v16 benchmark step study-01: rule:expert-v11 on v16-study

- Re-baselined: **385 of 420**; recorded gates: 347.
- Events: {'cut_ins': 6, 'free_road_stops': 1, 'override_episodes': 1, 'stops': 4}.
- Charge: {'status': 'complete', 'charged_seconds': 348.5779999999795, 'decisions': 803618, 'evaluation_episodes': 422, 'workers': 16}.

| Row | Case | Failures | Failing cars |
|---|---|---|---|
| 13 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 50 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.801, neighbour -0.01 (x0) |
| 52 | v12-val-la-nb-pasadena-model-merge-focused-1of16-medium | rolling_merge_quality | agent_0 match 0.807, neighbour -0.03 (x0) |
| 64 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.807, neighbour -0.19 (x0) |
| 66 | v12-val-la-nb-pasadena-model-merge-focused-1of16-medium | rolling_merge_quality | agent_0 match 0.814, neighbour -0.07 (x0) |
| 70 | v05-validation-i110-merge | rolling_merge_quality | agent_0 match 1.0, neighbour -3.58 (x2) |
| 84 | v05-validation-i110-merge | rolling_merge_quality | agent_0 match 1.0, neighbour -4.5 (x4) |
| 106 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.795, neighbour -0.17 (x0) |
| 112 | v05-validation-i110-merge | rolling_merge_quality | agent_4 match 0.571, neighbour -2.0 (x0) |
| 119 | ramp-eval-validation-4-lane-ramp180-ramp-started | rolling_merge_quality | agent_0 match 1.0, neighbour -4.5 (x1) |
| 142 | v05-val-0-passing | per_car_route_comfort_or_control, raw_request_jerk | - |
| 148 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.801, neighbour -0.61 (x0) |
| 150 | v12-val-la-nb-pasadena-model-merge-focused-1of16-medium | rolling_merge_quality | agent_0 match 0.814, neighbour -0.03 (x0) |
| 153 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 167 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 176 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.87, neighbour -2.8 (x0) |
| 211 | v05-val-0-cruise | per_car_route_comfort_or_control, raw_request_jerk | - |
| 220 | v12-val-la-nb-pasadena-model-merge-focused-1of16-medium | rolling_merge_quality | agent_0 match 0.832, neighbour -0.31 (x0) |
| 223 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 228 | ramp-eval-train-2-lane-ramp120-ramp-started | per_car_route_comfort_or_control, rolling_merge_quality, raw_request_jerk | agent_0 match 0.886, neighbour -0.57 (x0) |
| 248 | v12-val-la-nb-pasadena-model-merge-focused-1of16-medium | rolling_merge_quality | agent_0 match 0.731, neighbour -0.05 (x0) |
| 251 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 266 | v05-validation-i110-merge | per_car_route_comfort_or_control, rolling_merge_quality, raw_request_jerk | agent_0 match 0.801, neighbour -4.5 (x7) |
| 274 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.731, neighbour -0.02 (x0) |
| 276 | v12-val-la-nb-pasadena-model-merge-focused-1of16-medium | rolling_merge_quality | agent_0 match 0.756, neighbour -1.84 (x0) |
| 294 | v05-validation-i110-merge | rolling_merge_quality | agent_4 match 1.0, neighbour -4.5 (x2) |
| 302 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.669, neighbour -2.73 (x0); agent_4 match 0.776, neighbour -0.04 (x0) |
| 304 | v12-val-la-nb-pasadena-model-merge-focused-1of16-medium | rolling_merge_quality | agent_0 match 0.894, neighbour -2.34 (x0) |
| 324 | v05-val-0-passing | per_car_route_comfort_or_control, raw_request_jerk | - |
| 330 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.807, neighbour -0.01 (x0) |
| 332 | v12-val-la-nb-pasadena-model-merge-focused-1of16-medium | rolling_merge_quality | agent_0 match 0.819, neighbour -0.01 (x0) |
| 335 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
| 392 | v05-validation-i110-merge | rolling_merge_quality | agent_0 match 1.0, neighbour -3.01 (x1) |
| 406 | v05-validation-i110-merge | rolling_merge_quality | agent_0 match 1.0, neighbour -3.08 (x2) |
| 419 | v12-val-la-sb-adams-model-passing-4of16-medium | passing | - |
