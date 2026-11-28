# v16 benchmark step dev-b-01: rule:expert-v5 on v16-development-b

- Re-baselined: **39 of 42**; recorded gates: 34.
- Events: {'cut_ins': 1}.
- Charge: {'status': 'complete', 'charged_seconds': 50.84299999999348, 'decisions': 84035, 'evaluation_episodes': 44, 'workers': 16}.

| Row | Case | Failures | Failing cars |
|---|---|---|---|
| 34 | ramp-eval-validation-2-lane-ramp180-ramp-started | per_car_route_comfort_or_control, stable_merge, rolling_merge_quality, raw_request_jerk | - |
| 36 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.888, neighbour -0.14 (x0) |
| 38 | v12-val-la-nb-pasadena-model-merge-focused-1of16-medium | rolling_merge_quality | agent_0 match 0.894, neighbour -0.67 (x0) |
