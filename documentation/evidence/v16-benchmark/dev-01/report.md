# v16 benchmark step dev-01: rule:expert-v5 on v15-development

- Re-baselined: **64 of 70**; recorded gates: 54.
- Events: {'cut_ins': 2}.
- Expert v3 on the same rows (outputs/highway-merge-v15/phase-2/run-03): 62 re-baselined, 54 recorded; events {'cut_ins': 2}.
- Gained [9, 37], lost none (re-baselined); recorded gates gained none, lost none.
- Charge: {'status': 'complete', 'charged_seconds': 70.82900000002701, 'decisions': 139194, 'evaluation_episodes': 72, 'workers': 16}.

| Row | Case | Failures | Failing cars |
|---|---|---|---|
| 0 | v05-validation-i110-merge | rolling_merge_quality | agent_0 match 0.596, neighbour -2.5 (x0) |
| 8 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_6 match 0.72, neighbour -4.5 (x1) |
| 14 | v05-validation-i110-merge | rolling_merge_quality | agent_0 match 0.662, neighbour -4.5 (x23) |
| 22 | v12-val-la-nb-pasadena-model-merge-8of16-medium | rolling_merge_quality | agent_0 match 0.851, neighbour -0.08 (x0) |
| 24 | v12-val-la-nb-pasadena-model-merge-focused-1of16-medium | rolling_merge_quality | agent_0 match 1.0, neighbour -4.5 (x1) |
| 38 | v12-val-la-nb-pasadena-model-merge-focused-1of16-medium | rolling_merge_quality | agent_0 match 0.727, neighbour -0.17 (x0) |
