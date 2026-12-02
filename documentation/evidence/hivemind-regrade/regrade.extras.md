# The offline regrade, two more cuts (added after its tables were read)

From the saved regrade and the saved comparisons; nothing was simulated or graded again.

## By road: rows passing, and each driver against v05 under the same grading

A cell is rows passing; for a driver other than v05, "a to b" is its rows to v05's on the rows both ran, then the patterns better and worse and the sign test p. No alternative touches an I-110 row.

**Development rows (Phase 2): the two yield ramps**

| Driver | Rows | Today | restart_at_commit | from_commit | agreed_request | from_stop_line |
|---|---|---|---|---|---|---|
| `rule:hivemind-v05` | 96 | 80 | 86 | 95 | 83 | 94 |
| `rule:hivemind-v05-30s` | 96 | 80 to 80 (0 and 0, p = 1.0) | 86 to 86 (0 and 0, p = 1.0) | 95 to 95 (0 and 0, p = 1.0) | 83 to 83 (0 and 0, p = 1.0) | 94 to 94 (0 and 0, p = 1.0) |
| `rule:hivemind-v06` | 96 | 76 to 80 (4 and 7, p = 0.5488) | 83 to 86 (2 and 6, p = 0.2891) | 92 to 95 (1 and 4, p = 0.375) | 93 to 83 (6 and 0, p = 0.0312) | 95 to 94 (2 and 1, p = 1.0) |
| `rule:hivemind-v06-early` | 96 | 70 to 80 (3 and 12, p = 0.0352) | 80 to 86 (2 and 6, p = 0.2891) | 92 to 95 (1 and 4, p = 0.375) | 93 to 83 (6 and 0, p = 0.0312) | 95 to 94 (2 and 1, p = 1.0) |
| `rule:hivemind-v06-first` | 64 | 56 to 53 (3 and 2, p = 1.0) | 60 to 56 (3 and 0, p = 0.25) | 64 to 63 (1 and 0, p = 1.0) | 60 to 56 (3 and 0, p = 0.25) | 63 to 62 (1 and 0, p = 1.0) |
| `rule:hivemind-v06-near` | 96 | 86 to 80 (6 and 3, p = 0.5078) | 87 to 86 (3 and 4, p = 1.0) | 96 to 95 (1 and 0, p = 1.0) | 95 to 83 (6 and 1, p = 0.125) | 96 to 94 (2 and 0, p = 0.5) |
| `rule:hivemind-v06-near-fast` | 96 | 86 to 80 (8 and 4, p = 0.3877) | 86 to 86 (5 and 5, p = 1.0) | 89 to 95 (1 and 5, p = 0.2188) | 87 to 83 (6 and 4, p = 0.7539) | 89 to 94 (2 and 5, p = 0.4531) |

**Development rows (Phase 2): the I-110 lane end**

| Driver | Rows | Today | restart_at_commit | from_commit | agreed_request | from_stop_line |
|---|---|---|---|---|---|---|
| `rule:hivemind-v05` | 24 | 18 | 18 | 18 | 18 | 18 |
| `rule:hivemind-v05-30s` | 24 | 19 to 18 (1 and 0, p = 1.0) | 19 to 18 (1 and 0, p = 1.0) | 19 to 18 (1 and 0, p = 1.0) | 19 to 18 (1 and 0, p = 1.0) | 19 to 18 (1 and 0, p = 1.0) |
| `rule:hivemind-v06` | 24 | 20 to 18 (2 and 1, p = 1.0) | 20 to 18 (2 and 1, p = 1.0) | 20 to 18 (2 and 1, p = 1.0) | 20 to 18 (2 and 1, p = 1.0) | 20 to 18 (2 and 1, p = 1.0) |
| `rule:hivemind-v06-early` | 24 | 20 to 18 (2 and 1, p = 1.0) | 20 to 18 (2 and 1, p = 1.0) | 20 to 18 (2 and 1, p = 1.0) | 20 to 18 (2 and 1, p = 1.0) | 20 to 18 (2 and 1, p = 1.0) |
| `rule:hivemind-v06-first` | 16 | 13 to 13 (0 and 0, p = 1.0) | 13 to 13 (0 and 0, p = 1.0) | 13 to 13 (0 and 0, p = 1.0) | 13 to 13 (0 and 0, p = 1.0) | 13 to 13 (0 and 0, p = 1.0) |
| `rule:hivemind-v06-near` | 24 | 20 to 18 (2 and 1, p = 1.0) | 20 to 18 (2 and 1, p = 1.0) | 20 to 18 (2 and 1, p = 1.0) | 20 to 18 (2 and 1, p = 1.0) | 20 to 18 (2 and 1, p = 1.0) |
| `rule:hivemind-v06-near-fast` | 24 | 20 to 18 (2 and 1, p = 1.0) | 20 to 18 (2 and 1, p = 1.0) | 20 to 18 (2 and 1, p = 1.0) | 20 to 18 (2 and 1, p = 1.0) | 20 to 18 (2 and 1, p = 1.0) |

**Fresh rows (Phase 3): the two yield ramps**

| Driver | Rows | Today | restart_at_commit | from_commit | agreed_request | from_stop_line |
|---|---|---|---|---|---|---|
| `rule:hivemind-v05` | 80 | 59 | 67 | 76 | 62 | 77 |
| `rule:hivemind-v06-first` | 80 | 55 to 59 (3 and 5, p = 0.7266) | 69 to 67 (4 and 2, p = 0.6875) | 76 to 76 (1 and 1, p = 1.0) | 67 to 62 (5 and 1, p = 0.2188) | 76 to 77 (0 and 1, p = 1.0) |
| `rule:hivemind-v06-near` | 80 | 60 to 59 (7 and 6, p = 1.0) | 68 to 67 (6 and 4, p = 0.7539) | 75 to 76 (2 and 3, p = 1.0) | 73 to 62 (9 and 1, p = 0.0215) | 77 to 77 (1 and 1, p = 1.0) |

**Fresh rows (Phase 3): the I-110 lane end**

| Driver | Rows | Today | restart_at_commit | from_commit | agreed_request | from_stop_line |
|---|---|---|---|---|---|---|
| `rule:hivemind-v05` | 20 | 9 | 9 | 9 | 9 | 9 |
| `rule:hivemind-v06-first` | 20 | 15 to 9 (6 and 0, p = 0.0312) | 15 to 9 (6 and 0, p = 0.0312) | 15 to 9 (6 and 0, p = 0.0312) | 15 to 9 (6 and 0, p = 0.0312) | 15 to 9 (6 and 0, p = 0.0312) |
| `rule:hivemind-v06-near` | 20 | 16 to 9 (6 and 0, p = 0.0312) | 16 to 9 (6 and 0, p = 0.0312) | 16 to 9 (6 and 0, p = 0.0312) | 16 to 9 (6 and 0, p = 0.0312) | 16 to 9 (6 and 0, p = 0.0312) |

**New I-110 rows (the confirmation): the I-110 lane end**

| Driver | Rows | Today | restart_at_commit | from_commit | agreed_request | from_stop_line |
|---|---|---|---|---|---|---|
| `rule:hivemind-v05` | 40 | 29 | 29 | 29 | 29 | 29 |
| `rule:hivemind-v05-30s` | 40 | 30 to 29 (2 and 1, p = 1.0) | 30 to 29 (2 and 1, p = 1.0) | 30 to 29 (2 and 1, p = 1.0) | 30 to 29 (2 and 1, p = 1.0) | 30 to 29 (2 and 1, p = 1.0) |

**First held-out set (plan v01): the two yield ramps**

| Driver | Rows | Today | restart_at_commit | from_commit | agreed_request | from_stop_line |
|---|---|---|---|---|---|---|
| `rule:expert-v12` | 64 | 48 to 55 (0 and 3, p = 0.25) | 49 to 56 (0 and 3, p = 0.25) | 57 to 62 (0 and 2, p = 0.5) | 48 to 55 (0 and 3, p = 0.25) | 56 to 60 (1 and 2, p = 1.0) |
| `rule:hivemind-v05` | 64 | 55 | 56 | 62 | 55 | 60 |
| `rule:hivemind-v05-notice` | 64 | 52 to 55 (0 and 2, p = 0.5) | 53 to 56 (0 and 2, p = 0.5) | 60 to 62 (0 and 1, p = 1.0) | 52 to 55 (0 and 2, p = 0.5) | 59 to 60 (1 and 1, p = 1.0) |

**First held-out set (plan v01): the I-110 lane end**

| Driver | Rows | Today | restart_at_commit | from_commit | agreed_request | from_stop_line |
|---|---|---|---|---|---|---|
| `rule:expert-v12` | 16 | 8 to 11 (2 and 4, p = 0.6875) | 8 to 11 (2 and 4, p = 0.6875) | 8 to 11 (2 and 4, p = 0.6875) | 8 to 11 (2 and 4, p = 0.6875) | 8 to 11 (2 and 4, p = 0.6875) |
| `rule:hivemind-v05` | 16 | 11 | 11 | 11 | 11 | 11 |
| `rule:hivemind-v05-notice` | 16 | 8 to 11 (2 and 4, p = 0.6875) | 8 to 11 (2 and 4, p = 0.6875) | 8 to 11 (2 and 4, p = 0.6875) | 8 to 11 (2 and 4, p = 0.6875) | 8 to 11 (2 and 4, p = 0.6875) |

## The rows that newly pass: seconds on the road against v05

All 16 vehicles, summed over the rows that pass under the alternative and not today; negative is less time than v05 on the same rows. The first held-out set has no saved seconds on the road.

| Rows | Driver | Alternative | Newly passing | Seconds on them | Of them slower | All rows |
|---|---|---|---|---|---|---|
| New I-110 rows (the confirmation) | `rule:hivemind-v05-30s` | restart_at_commit | 0 | +0.0 | 0 | -45.1 over 40 |
| New I-110 rows (the confirmation) | `rule:hivemind-v05-30s` | from_commit | 0 | +0.0 | 0 | -45.1 over 40 |
| New I-110 rows (the confirmation) | `rule:hivemind-v05-30s` | agreed_request | 0 | +0.0 | 0 | -45.1 over 40 |
| New I-110 rows (the confirmation) | `rule:hivemind-v05-30s` | from_stop_line | 0 | +0.0 | 0 | -45.1 over 40 |
| Development rows (Phase 2) | `rule:hivemind-v05-30s` | restart_at_commit | 6 | +0.0 | 0 | +15.0 over 120 |
| Development rows (Phase 2) | `rule:hivemind-v05-30s` | from_commit | 15 | +0.0 | 0 | +15.0 over 120 |
| Development rows (Phase 2) | `rule:hivemind-v05-30s` | agreed_request | 3 | +0.0 | 0 | +15.0 over 120 |
| Development rows (Phase 2) | `rule:hivemind-v05-30s` | from_stop_line | 14 | +0.0 | 0 | +15.0 over 120 |
| Development rows (Phase 2) | `rule:hivemind-v06-early` | restart_at_commit | 10 | -6.2 | 7 | -323.6 over 120 |
| Development rows (Phase 2) | `rule:hivemind-v06-early` | from_commit | 22 | -82.3 | 13 | -323.6 over 120 |
| Development rows (Phase 2) | `rule:hivemind-v06-early` | agreed_request | 23 | -82.6 | 14 | -323.6 over 120 |
| Development rows (Phase 2) | `rule:hivemind-v06-early` | from_stop_line | 25 | -83.4 | 15 | -323.6 over 120 |
| Development rows (Phase 2) | `rule:hivemind-v06-first` | restart_at_commit | 4 | -36.4 | 1 | -135.4 over 80 |
| Development rows (Phase 2) | `rule:hivemind-v06-first` | from_commit | 8 | -36.4 | 3 | -135.4 over 80 |
| Development rows (Phase 2) | `rule:hivemind-v06-first` | agreed_request | 4 | -36.4 | 1 | -135.4 over 80 |
| Development rows (Phase 2) | `rule:hivemind-v06-first` | from_stop_line | 7 | -36.6 | 2 | -135.4 over 80 |
| Development rows (Phase 2) | `rule:hivemind-v06-near-fast` | restart_at_commit | 0 | +0.0 | 0 | -121.5 over 120 |
| Development rows (Phase 2) | `rule:hivemind-v06-near-fast` | from_commit | 3 | +26.6 | 3 | -121.5 over 120 |
| Development rows (Phase 2) | `rule:hivemind-v06-near-fast` | agreed_request | 1 | +15.6 | 1 | -121.5 over 120 |
| Development rows (Phase 2) | `rule:hivemind-v06-near-fast` | from_stop_line | 3 | +26.6 | 3 | -121.5 over 120 |
| Development rows (Phase 2) | `rule:hivemind-v06-near` | restart_at_commit | 1 | +4.7 | 1 | +1.7 over 120 |
| Development rows (Phase 2) | `rule:hivemind-v06-near` | from_commit | 10 | +27.4 | 6 | +1.7 over 120 |
| Development rows (Phase 2) | `rule:hivemind-v06-near` | agreed_request | 9 | +44.1 | 6 | +1.7 over 120 |
| Development rows (Phase 2) | `rule:hivemind-v06-near` | from_stop_line | 10 | +27.4 | 6 | +1.7 over 120 |
| Development rows (Phase 2) | `rule:hivemind-v06` | restart_at_commit | 7 | -65.7 | 3 | -222.1 over 120 |
| Development rows (Phase 2) | `rule:hivemind-v06` | from_commit | 16 | -120.6 | 7 | -222.1 over 120 |
| Development rows (Phase 2) | `rule:hivemind-v06` | agreed_request | 17 | -124.4 | 8 | -222.1 over 120 |
| Development rows (Phase 2) | `rule:hivemind-v06` | from_stop_line | 19 | -125.1 | 9 | -222.1 over 120 |
| Fresh rows (Phase 3) | `rule:hivemind-v06-first` | restart_at_commit | 14 | -19.3 | 5 | -55.1 over 100 |
| Fresh rows (Phase 3) | `rule:hivemind-v06-first` | from_commit | 21 | -23.6 | 9 | -55.1 over 100 |
| Fresh rows (Phase 3) | `rule:hivemind-v06-first` | agreed_request | 12 | -18.7 | 5 | -55.1 over 100 |
| Fresh rows (Phase 3) | `rule:hivemind-v06-first` | from_stop_line | 21 | -23.6 | 9 | -55.1 over 100 |
| Fresh rows (Phase 3) | `rule:hivemind-v06-near` | restart_at_commit | 8 | -9.9 | 3 | +325.6 over 100 |
| Fresh rows (Phase 3) | `rule:hivemind-v06-near` | from_commit | 15 | +99.6 | 9 | +325.6 over 100 |
| Fresh rows (Phase 3) | `rule:hivemind-v06-near` | agreed_request | 13 | +103.9 | 8 | +325.6 over 100 |
| Fresh rows (Phase 3) | `rule:hivemind-v06-near` | from_stop_line | 17 | +137.4 | 10 | +325.6 over 100 |
