# v16 benchmark step dev-b-03: rule:expert-v10 on v16-development-b

- Re-baselined: **40 of 42**; recorded gates: 37.
- Events: {'cut_ins': 1}.
- Charge: {'status': 'complete', 'charged_seconds': 48.26600000006147, 'decisions': 84065, 'evaluation_episodes': 44, 'workers': 16}.

| Row | Case | Failures | Failing cars |
|---|---|---|---|
| 0 | v05-validation-i110-merge | per_car_route_comfort_or_control, raw_request_jerk | - |
| 34 | ramp-eval-validation-2-lane-ramp180-ramp-started | per_car_route_comfort_or_control, stable_merge, rolling_merge_quality, raw_request_jerk | - |
