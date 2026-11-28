# v16 benchmark step dev-04: rule:expert-v9 on v15-development

- Re-baselined: **64 of 70**; recorded gates: 58.
- Events: {'cut_ins': 2}.
- Expert v3 on the same rows (outputs/highway-merge-v15/phase-2/run-03): 62 re-baselined, 54 recorded; events {'cut_ins': 2}.
- Gained [9, 37], lost none (re-baselined); recorded gates gained [37, 39, 53, 67], lost none.
- Charge: {'status': 'complete', 'charged_seconds': 67.45299999997951, 'decisions': 139216, 'evaluation_episodes': 72, 'workers': 16}.

| Row | Case | Failures | Failing cars |
|---|---|---|---|
| 0 | v05-validation-i110-merge | rolling_merge_quality | agent_0 match 0.596, neighbour -2.5 (x0) |
| 8 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_6 match 0.795, neighbour -4.5 (x1) |
| 14 | v05-validation-i110-merge | rolling_merge_quality | agent_0 match 0.662, neighbour -4.5 (x23) |
| 22 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.85, neighbour -0.04 (x0) |
| 24 | v12-val-la-nb-pasadena-model-merge-focused-1of16-medium | rolling_merge_quality | agent_0 match 1.0, neighbour -4.5 (x1) |
| 38 | v12-val-la-nb-pasadena-model-merge-focused-1of16-medium | rolling_merge_quality | agent_0 match 0.806, neighbour -0.14 (x0) |
