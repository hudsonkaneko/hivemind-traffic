# Hive-mind plan v02, decision H-25: the gate question, sized offline

Saved episodes graded again; nothing was simulated and no gate was changed. "Today" is option 1, the grading the fresh rows are reported with. Every number under an alternative is a what-if on rows that have been seen. Rows with a radio fault are left out.

- **Check:** today's grading reproduced the saved verdict on all 1440 rows.

## Development rows (Phase 2)

| Driver | Rows | Today | restart_at_commit | from_commit | agreed_request | from_stop_line |
|---|---|---|---|---|---|---|
| `rule:hivemind-v05` | 120 | 98 | 104 (+6, -0) | 113 (+15, -0) | 101 (+3, -0) | 112 (+14, -0) |
| `rule:hivemind-v05-30s` | 120 | 99 | 105 (+6, -0) | 114 (+15, -0) | 102 (+3, -0) | 113 (+14, -0) |
| `rule:hivemind-v06` | 120 | 96 | 103 (+7, -0) | 112 (+16, -0) | 113 (+17, -0) | 115 (+19, -0) |
| `rule:hivemind-v06-early` | 120 | 90 | 100 (+10, -0) | 112 (+22, -0) | 113 (+23, -0) | 115 (+25, -0) |
| `rule:hivemind-v06-first` | 80 | 69 | 73 (+4, -0) | 77 (+8, -0) | 73 (+4, -0) | 76 (+7, -0) |
| `rule:hivemind-v06-near` | 120 | 106 | 107 (+1, -0) | 116 (+10, -0) | 115 (+9, -0) | 116 (+10, -0) |
| `rule:hivemind-v06-near-fast` | 120 | 106 | 106 (+0, -0) | 109 (+3, -0) | 107 (+1, -0) | 109 (+3, -0) |

**With all 16 cars ours**

| Driver | Rows | Today | restart_at_commit | from_commit | agreed_request | from_stop_line |
|---|---|---|---|---|---|---|
| `rule:hivemind-v05` | 36 | 29 | 30 | 34 | 29 | 33 |
| `rule:hivemind-v05-30s` | 36 | 30 | 31 | 35 | 30 | 34 |
| `rule:hivemind-v06` | 36 | 23 | 27 | 31 | 34 | 34 |
| `rule:hivemind-v06-early` | 36 | 21 | 27 | 31 | 34 | 34 |
| `rule:hivemind-v06-first` | 24 | 20 | 22 | 24 | 22 | 23 |
| `rule:hivemind-v06-near` | 36 | 27 | 28 | 34 | 33 | 34 |
| `rule:hivemind-v06-near-fast` | 36 | 30 | 30 | 32 | 30 | 32 |

**Against v05 under the same grading** (rows passing to v05's on the rows both ran; patterns better and worse; sign test p)

| Driver | Today | restart_at_commit | from_commit | agreed_request | from_stop_line |
|---|---|---|---|---|---|
| `rule:hivemind-v05-30s` | 99 to 98; 1 and 0; p = 1.0 | 105 to 104; 1 and 0; p = 1.0 | 114 to 113; 1 and 0; p = 1.0 | 102 to 101; 1 and 0; p = 1.0 | 113 to 112; 1 and 0; p = 1.0 |
| `rule:hivemind-v06` | 96 to 98; 6 and 8; p = 0.7905 | 103 to 104; 4 and 7; p = 0.5488 | 112 to 113; 3 and 5; p = 0.7266 | 113 to 101; 8 and 1; p = 0.0391 | 115 to 112; 4 and 2; p = 0.6875 |
| `rule:hivemind-v06-early` | 90 to 98; 5 and 13; p = 0.0963 | 100 to 104; 4 and 7; p = 0.5488 | 112 to 113; 3 and 5; p = 0.7266 | 113 to 101; 8 and 1; p = 0.0391 | 115 to 112; 4 and 2; p = 0.6875 |
| `rule:hivemind-v06-first` | 69 to 66; 3 and 2; p = 1.0 | 73 to 69; 3 and 0; p = 0.25 | 77 to 76; 1 and 0; p = 1.0 | 73 to 69; 3 and 0; p = 0.25 | 76 to 75; 1 and 0; p = 1.0 |
| `rule:hivemind-v06-near` | 106 to 98; 8 and 4; p = 0.3877 | 107 to 104; 5 and 5; p = 1.0 | 116 to 113; 3 and 1; p = 0.625 | 115 to 101; 8 and 2; p = 0.1094 | 116 to 112; 4 and 1; p = 0.375 |
| `rule:hivemind-v06-near-fast` | 106 to 98; 10 and 5; p = 0.3018 | 106 to 104; 7 and 6; p = 1.0 | 109 to 113; 3 and 6; p = 0.5078 | 107 to 101; 8 and 5; p = 0.5811 | 109 to 112; 4 and 6; p = 0.7539 |

**Rows that newly pass, and their merges against v05** (rows; merging cars; seconds sooner each)

- `rule:hivemind-v05-30s`, restart_at_commit: rows [11, 71, 91, 107, 120, 126]; 13 merging cars, 0.0 s sooner each (+0.0 s in all).
- `rule:hivemind-v05-30s`, from_commit: rows [1, 5, 7, 9, 11, 51, 65, 67, 71, 85, 87, 91, 107, 120, 126]; 36 merging cars, 0.0 s sooner each (+0.0 s in all).
- `rule:hivemind-v05-30s`, agreed_request: rows [107, 120, 126]; 4 merging cars, 0.0 s sooner each (+0.0 s in all).
- `rule:hivemind-v05-30s`, from_stop_line: rows [5, 7, 9, 11, 51, 65, 67, 71, 85, 87, 91, 107, 120, 126]; 32 merging cars, 0.0 s sooner each (+0.0 s in all).
- `rule:hivemind-v06`, restart_at_commit: rows [5, 7, 11, 31, 51, 131, 151]; 20 merging cars, 6.03 s sooner each (+120.5 s in all).
- `rule:hivemind-v06`, from_commit: rows [1, 3, 5, 7, 8, 11, 29, 31, 47, 51, 67, 87, 88, 91, 131, 151]; 45 merging cars, 6.18 s sooner each (+278.3 s in all).
- `rule:hivemind-v06`, agreed_request: rows [1, 3, 4, 5, 7, 8, 9, 11, 21, 29, 31, 47, 67, 87, 88, 131, 151]; 51 merging cars, 6.38 s sooner each (+325.2 s in all).
- `rule:hivemind-v06`, from_stop_line: rows [1, 3, 4, 5, 7, 8, 9, 11, 21, 29, 31, 47, 51, 67, 87, 88, 91, 131, 151]; 56 merging cars, 5.92 s sooner each (+331.6 s in all).
- `rule:hivemind-v06-early`, restart_at_commit: rows [5, 7, 21, 28, 30, 31, 51, 102, 145, 150]; 23 merging cars, 5.91 s sooner each (+135.9 s in all).
- `rule:hivemind-v06-early`, from_commit: rows [3, 5, 7, 8, 11, 21, 28, 29, 30, 31, 42, 47, 51, 65, 67, 85, 87, 88, 91, 102, 145, 150]; 53 merging cars, 6.24 s sooner each (+330.8 s in all).
- `rule:hivemind-v06-early`, agreed_request: rows [1, 3, 4, 5, 7, 8, 9, 11, 21, 28, 29, 30, 31, 42, 47, 65, 67, 85, 87, 88, 102, 145, 150]; 59 merging cars, 6.21 s sooner each (+366.1 s in all).
- `rule:hivemind-v06-early`, from_stop_line: rows [1, 3, 4, 5, 7, 8, 9, 11, 21, 28, 29, 30, 31, 42, 47, 51, 65, 67, 85, 87, 88, 91, 102, 145, 150]; 64 merging cars, 5.82 s sooner each (+372.6 s in all).
- `rule:hivemind-v06-first`, restart_at_commit: rows [1, 3, 107, 145]; 11 merging cars, 5.63 s sooner each (+61.9 s in all).
- `rule:hivemind-v06-first`, from_commit: rows [1, 3, 5, 7, 65, 85, 107, 145]; 20 merging cars, 3.16 s sooner each (+63.2 s in all).
- `rule:hivemind-v06-first`, agreed_request: rows [1, 3, 107, 145]; 11 merging cars, 5.63 s sooner each (+61.9 s in all).
- `rule:hivemind-v06-first`, from_stop_line: rows [3, 5, 7, 65, 85, 107, 145]; 16 merging cars, 3.69 s sooner each (+59.0 s in all).
- `rule:hivemind-v06-near`, restart_at_commit: rows [5]; 2 merging cars, 4.9 s sooner each (+9.8 s in all).
- `rule:hivemind-v06-near`, from_commit: rows [1, 3, 4, 5, 8, 9, 11, 71, 88, 91]; 30 merging cars, 4.31 s sooner each (+129.4 s in all).
- `rule:hivemind-v06-near`, agreed_request: rows [1, 3, 5, 8, 9, 11, 71, 88, 91]; 27 merging cars, 3.62 s sooner each (+97.8 s in all).
- `rule:hivemind-v06-near`, from_stop_line: rows [1, 3, 4, 5, 8, 9, 11, 71, 88, 91]; 30 merging cars, 4.31 s sooner each (+129.4 s in all).
- `rule:hivemind-v06-near-fast`, from_commit: rows [5, 11, 71]; 8 merging cars, -0.24 s sooner each (-1.9 s in all).
- `rule:hivemind-v06-near-fast`, agreed_request: rows [71]; 2 merging cars, 2.45 s sooner each (+4.9 s in all).
- `rule:hivemind-v06-near-fast`, from_stop_line: rows [5, 11, 71]; 8 merging cars, -0.24 s sooner each (-1.9 s in all).

## Fresh rows (Phase 3)

| Driver | Rows | Today | restart_at_commit | from_commit | agreed_request | from_stop_line |
|---|---|---|---|---|---|---|
| `rule:hivemind-v05` | 100 | 68 | 76 (+8, -0) | 85 (+17, -0) | 71 (+3, -0) | 86 (+18, -0) |
| `rule:hivemind-v06-first` | 100 | 70 | 84 (+14, -0) | 91 (+21, -0) | 82 (+12, -0) | 91 (+21, -0) |
| `rule:hivemind-v06-near` | 100 | 76 | 84 (+8, -0) | 91 (+15, -0) | 89 (+13, -0) | 93 (+17, -0) |

**With all 16 cars ours**

| Driver | Rows | Today | restart_at_commit | from_commit | agreed_request | from_stop_line |
|---|---|---|---|---|---|---|
| `rule:hivemind-v05` | 30 | 15 | 16 | 22 | 15 | 23 |
| `rule:hivemind-v06-first` | 30 | 17 | 25 | 27 | 25 | 27 |
| `rule:hivemind-v06-near` | 30 | 20 | 22 | 27 | 28 | 29 |

**Against v05 under the same grading** (rows passing to v05's on the rows both ran; patterns better and worse; sign test p)

| Driver | Today | restart_at_commit | from_commit | agreed_request | from_stop_line |
|---|---|---|---|---|---|
| `rule:hivemind-v06-first` | 70 to 68; 9 and 5; p = 0.424 | 84 to 76; 10 and 2; p = 0.0386 | 91 to 85; 7 and 1; p = 0.0703 | 82 to 71; 11 and 1; p = 0.0063 | 91 to 86; 6 and 1; p = 0.125 |
| `rule:hivemind-v06-near` | 76 to 68; 13 and 6; p = 0.1671 | 84 to 76; 12 and 4; p = 0.0768 | 91 to 85; 8 and 3; p = 0.2266 | 89 to 71; 15 and 1; p = 0.0005 | 93 to 86; 7 and 1; p = 0.0703 |

**Rows that newly pass, and their merges against v05** (rows; merging cars; seconds sooner each)

- `rule:hivemind-v06-first`, restart_at_commit: rows [1, 2, 4, 6, 9, 10, 12, 15, 50, 60, 70, 72, 75, 77]; 42 merging cars, 2.1 s sooner each (+88.3 s in all).
- `rule:hivemind-v06-first`, from_commit: rows [0, 1, 2, 3, 4, 6, 9, 10, 12, 15, 40, 42, 44, 45, 46, 50, 60, 70, 72, 75, 77]; 67 merging cars, 1.84 s sooner each (+123.1 s in all).
- `rule:hivemind-v06-first`, agreed_request: rows [1, 2, 4, 6, 9, 10, 12, 15, 46, 72, 75, 77]; 38 merging cars, 2.46 s sooner each (+93.4 s in all).
- `rule:hivemind-v06-first`, from_stop_line: rows [0, 1, 2, 3, 4, 6, 9, 10, 12, 15, 40, 42, 44, 45, 46, 50, 60, 70, 72, 75, 77]; 67 merging cars, 1.84 s sooner each (+123.1 s in all).
- `rule:hivemind-v06-near`, restart_at_commit: rows [1, 8, 44, 45, 50, 60, 70, 77]; 20 merging cars, 2.0 s sooner each (+40.0 s in all).
- `rule:hivemind-v06-near`, from_commit: rows [1, 2, 3, 6, 7, 8, 9, 42, 44, 45, 49, 50, 60, 70, 77]; 42 merging cars, 0.71 s sooner each (+29.8 s in all).
- `rule:hivemind-v06-near`, agreed_request: rows [1, 2, 3, 4, 6, 8, 9, 10, 42, 44, 45, 49, 77]; 39 merging cars, 1.04 s sooner each (+40.5 s in all).
- `rule:hivemind-v06-near`, from_stop_line: rows [1, 2, 3, 4, 6, 7, 8, 9, 10, 42, 44, 45, 49, 50, 60, 70, 77]; 50 merging cars, 0.54 s sooner each (+26.9 s in all).

## New I-110 rows (the confirmation)

| Driver | Rows | Today | restart_at_commit | from_commit | agreed_request | from_stop_line |
|---|---|---|---|---|---|---|
| `rule:hivemind-v05` | 40 | 29 | 29 (+0, -0) | 29 (+0, -0) | 29 (+0, -0) | 29 (+0, -0) |
| `rule:hivemind-v05-30s` | 40 | 30 | 30 (+0, -0) | 30 (+0, -0) | 30 (+0, -0) | 30 (+0, -0) |

**With all 16 cars ours**

| Driver | Rows | Today | restart_at_commit | from_commit | agreed_request | from_stop_line |
|---|---|---|---|---|---|---|
| `rule:hivemind-v05` | 20 | 17 | 17 | 17 | 17 | 17 |
| `rule:hivemind-v05-30s` | 20 | 18 | 18 | 18 | 18 | 18 |

**Against v05 under the same grading** (rows passing to v05's on the rows both ran; patterns better and worse; sign test p)

| Driver | Today | restart_at_commit | from_commit | agreed_request | from_stop_line |
|---|---|---|---|---|---|
| `rule:hivemind-v05-30s` | 30 to 29; 2 and 1; p = 1.0 | 30 to 29; 2 and 1; p = 1.0 | 30 to 29; 2 and 1; p = 1.0 | 30 to 29; 2 and 1; p = 1.0 | 30 to 29; 2 and 1; p = 1.0 |

**Rows that newly pass, and their merges against v05** (rows; merging cars; seconds sooner each)


## First held-out set (plan v01)

| Driver | Rows | Today | restart_at_commit | from_commit | agreed_request | from_stop_line |
|---|---|---|---|---|---|---|
| `rule:expert-v12` | 80 | 56 | 57 (+1, -0) | 65 (+9, -0) | 56 (+0, -0) | 64 (+8, -0) |
| `rule:hivemind-v05` | 80 | 66 | 67 (+1, -0) | 73 (+7, -0) | 66 (+1, -1) | 71 (+7, -2) |
| `rule:hivemind-v05-notice` | 80 | 60 | 61 (+1, -0) | 68 (+8, -0) | 60 (+0, -0) | 67 (+7, -0) |

**With all 16 cars ours**

| Driver | Rows | Today | restart_at_commit | from_commit | agreed_request | from_stop_line |
|---|---|---|---|---|---|---|
| `rule:expert-v12` | 24 | 13 | 13 | 17 | 13 | 17 |
| `rule:hivemind-v05` | 24 | 17 | 17 | 21 | 17 | 21 |
| `rule:hivemind-v05-notice` | 24 | 13 | 13 | 17 | 13 | 17 |

**Against v05 under the same grading** (rows passing to v05's on the rows both ran; patterns better and worse; sign test p)

| Driver | Today | restart_at_commit | from_commit | agreed_request | from_stop_line |
|---|---|---|---|---|---|
| `rule:expert-v12` | 56 to 66; 2 and 7; p = 0.1797 | 57 to 67; 2 and 7; p = 0.1797 | 65 to 73; 2 and 6; p = 0.2891 | 56 to 66; 2 and 7; p = 0.1797 | 64 to 71; 3 and 6; p = 0.5078 |
| `rule:hivemind-v05-notice` | 60 to 66; 2 and 6; p = 0.2891 | 61 to 67; 2 and 6; p = 0.2891 | 68 to 73; 2 and 5; p = 0.4531 | 60 to 66; 2 and 6; p = 0.2891 | 67 to 71; 3 and 5; p = 0.7266 |

**Rows that newly pass, and their merges against v05** (rows; merging cars; seconds sooner each)

- `rule:expert-v12`, restart_at_commit: rows [34]; 3 merging cars, 0.0 s sooner each (+0.0 s in all).
- `rule:expert-v12`, from_commit: rows [2, 3, 4, 7, 23, 31, 34, 35, 39]; 23 merging cars, -1.72 s sooner each (-39.5 s in all).
- `rule:expert-v12`, from_stop_line: rows [2, 3, 4, 7, 23, 31, 34, 35]; 21 merging cars, -1.69 s sooner each (-35.4 s in all).
- `rule:hivemind-v05-notice`, restart_at_commit: rows [34]; 3 merging cars, 0.0 s sooner each (+0.0 s in all).
- `rule:hivemind-v05-notice`, from_commit: rows [2, 4, 7, 15, 23, 31, 34, 39]; 21 merging cars, -0.45 s sooner each (-9.5 s in all).
- `rule:hivemind-v05-notice`, from_stop_line: rows [2, 4, 7, 15, 23, 31, 34]; 19 merging cars, -0.26 s sooner each (-4.9 s in all).

