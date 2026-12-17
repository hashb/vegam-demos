### Solver cost on the same path: moving ends vs rest-to-rest

| States | Solver | Solved, moving / rest | Median ms, moving / rest | p95 ms, moving / rest |
|---|---|---|---|---|
| v0.1 | TOPPRA | 200/200 / 200/200 | 3.17 / 3.18 | 5.46 / 5.48 |
| v0.1 | TOPPRA3 | 197/200 / 200/200 | 3.69 / 6.54 | 6.33 / 9.22 |
| v0.1_a0.1 | TOPPRA | 199/200 / 200/200 | 5.37 / 5.45 | 31.08 / 30.32 |
| v0.1_a0.1 | TOPPRA3 | 165/200 / 200/200 | 4.13 / 6.85 | 10.67 / 11.58 |
| v0.3 | TOPPRA | 143/200 / 200/200 | 3.15 / 3.13 | 5.75 / 5.58 |
| v0.3 | TOPPRA3 | 62/200 / 200/200 | 4.41 / 7.63 | 11.88 / 12.47 |
| v0.3_a0.3 | TOPPRA | 139/200 / 200/200 | 3.60 / 3.47 | 8.73 / 8.49 |
| v0.3_a0.3 | TOPPRA3 | 26/200 / 200/200 | 7.13 / 6.51 | 21.67 / 10.26 |
| v0.5_a0.5 | TOPPRA | 67/200 / 200/200 | 3.79 / 3.53 | 7.34 / 6.59 |
| v0.5_a0.5 | TOPPRA3 | 3/200 / 200/200 | 10.74 / 7.07 | 52.92 / 11.18 |

### Ruckig-style states: which path

| States | Ruckig solved | Ruckig median µs | TOPPRA3 on stateToStatePath solved | TOPPRA3 on Ruckig's path solved | its median ms | its p95 ms | its duration / Ruckig's (median, max) |
|---|---|---|---|---|---|---|---|
| v0.1 | 200/200 | 6 | 197/200 | 198/200 | 7.54 | 43.74 | 1.0035, 1.0184 |
| v0.1_a0.1 | 199/200 | 6 | 165/200 | 197/200 | 8.60 | 97.88 | 1.0039, 1.0478 |
| v0.3 | 200/200 | 6 | 62/200 | 199/200 | 8.08 | 46.68 | 1.0052, 1.0294 |
| v0.3_a0.3 | 186/200 | 6 | 26/200 | 166/200 | 8.31 | 65.48 | 1.0072, 1.0296 |
| v0.5_a0.5 | 152/200 | 7 | 3/200 | 123/200 | 9.03 | 43.89 | 1.0102, 1.0304 |

### Checks on solved moving-end trajectories

- Largest end-state error (position, velocity, acceleration): 7.9e-09
- Largest sampled limit ratio: 1.00010

### Why moving-end solves failed (stateToStatePath)

| Solver | Reason | Count |
|---|---|---|
| TOPPRA | ERR_FAIL_CONTROLLABLE:uncontrollable | 172 |
| TOPPRA | ERR_FAIL_FORWARD_PASS:start_too_fast | 80 |
| TOPPRA3 | ERR_FAIL_CONTROLLABLE:uncontrollable | 173 |
| TOPPRA3 | ERR_FAIL_FORWARD_PASS:start_too_fast | 79 |
| TOPPRA3 | ERR_FAIL_JERK_REFINEMENT:jerk_unreachable | 283 |
| TOPPRA3 | ERR_FAIL_JERK_REFINEMENT:start_too_fast | 6 |
| TOPPRA3 | ERR_LIMITS_NOT_SATISFIED:jerk_unreachable | 6 |

TOPPRA: 252 failed solves, median 9.3 ms, p95 20.6 ms

TOPPRA3: 547 failed solves, median 18.0 ms, p95 61.5 ms

TOPPRA3 on Ruckig path: 52 failed solves, median 37.1 ms, p95 304.4 ms
