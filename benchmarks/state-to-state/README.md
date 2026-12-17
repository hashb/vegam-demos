# State-to-state: nonzero start and end states

This benchmark measures the prototype of nonzero start and end states in
vegam (`BoundaryConditions`, `stateToStatePath`; vegam-topp3-dev branch
`claude/project-thread-joooqn`). It asks two questions:

1. What do moving ends cost the solver, compared with rest-to-rest on the same path?
2. Which path makes Ruckig-style arbitrary states solvable?

## Inputs

[`state_to_state.cpp`](state_to_state.cpp) draws 200 problems per row from
Ruckig's benchmark distribution: 6 joints, positions from N(0, 4), and
per-joint velocity, acceleration and jerk limits from U(0.1, 12). Start and goal
velocities and accelerations are uniform within ±`frac` of each joint's limits.
`v0.3_a0.3` means up to 30% of the velocity limit and 30% of the acceleration
limit, for example. TOPPRA runs with velocity and acceleration limits. TOPPRA3
also gets the jerk limits.

For each problem:

- `vegam::stateToStatePath` builds a path whose ends reproduce the states.
  TOPPRA and TOPPRA3 solve it with the boundary states, then rest-to-rest on
  the same path.
- Ruckig Community 0.19.6 (commit 4b30fdc) solves the states directly.
- TOPPRA3 retimes the geometric path of Ruckig's trajectory, with $s = t$ and
  so $\dot s = 1$, $\ddot s = 0$ at the ends. That trajectory is computed with
  2% lower limits, so that Ruckig's own timing is strictly feasible on its path.

Compute times are the best of 3 runs on a 4-core Intel Xeon at 2.3 GHz.

## Results

### 1. Solver cost on the same path

| States | Solver | Solved, moving / rest | Median ms, moving / rest | p95 ms, moving / rest |
|---|---|---|---|---|
| v0.1 | TOPPRA | 200 / 200 | 3.17 / 3.18 | 5.46 / 5.48 |
| v0.1 | TOPPRA3 | 197 / 200 | 3.69 / 6.54 | 6.33 / 9.22 |
| v0.1_a0.1 | TOPPRA | 199 / 200 | 5.37 / 5.45 | 31.08 / 30.32 |
| v0.1_a0.1 | TOPPRA3 | 165 / 200 | 4.13 / 6.85 | 10.67 / 11.58 |
| v0.3 | TOPPRA | 143 / 200 | 3.15 / 3.13 | 5.75 / 5.58 |
| v0.3 | TOPPRA3 | 62 / 200 | 4.41 / 7.63 | 11.88 / 12.47 |
| v0.3_a0.3 | TOPPRA | 139 / 200 | 3.60 / 3.47 | 8.73 / 8.49 |
| v0.3_a0.3 | TOPPRA3 | 26 / 200 | 7.13 / 6.51 | 21.67 / 10.26 |
| v0.5_a0.5 | TOPPRA | 67 / 200 | 3.79 / 3.53 | 7.34 / 6.59 |
| v0.5_a0.5 | TOPPRA3 | 3 / 200 | 10.74 / 7.07 | 52.92 / 11.18 |

Moving ends cost TOPPRA nothing measurable: the problem has the same size and
the same passes. TOPPRA3 is about 40% faster with moving ends at small states,
because an end that moves needs no endpoint grid halving (8 extra gridpoints
per end) and no extra jerk samples there. Every solved trajectory matches the
boundary states to within 8e-9, and no sampled limit is exceeded by more than
0.01%.

The solve rate is the problem. On a fixed path all joints move together, so a
velocity that points away from the goal, or a curve near a moving end, can
leave no feasible timing. Of the moving-end solves that failed, 172 (TOPPRA)
found no controllable velocity somewhere along the path, and 80 started too
fast to slow down for it. TOPPRA3 adds 289 where the jerk limits cannot
connect the fixed end states. Those stop after 8 programs without progress,
so a failed TOPPRA3 solve takes 18 ms (median) instead of seconds. At larger
states the few TOPPRA3 solves that succeed are also slower than rest-to-rest.

### 2. Which path

| States | Ruckig solved | Ruckig median µs | TOPPRA3 on `stateToStatePath` solved | TOPPRA3 on Ruckig's path solved | Its median ms | Its p95 ms | Its duration / Ruckig's (median, max) |
|---|---|---|---|---|---|---|---|
| v0.1 | 200 | 6 | 197 | 198 | 7.54 | 43.74 | 1.0035, 1.0184 |
| v0.1_a0.1 | 199 | 6 | 165 | 197 | 8.60 | 97.88 | 1.0039, 1.0478 |
| v0.3 | 200 | 6 | 62 | 199 | 8.08 | 46.68 | 1.0052, 1.0294 |
| v0.3_a0.3 | 186 | 6 | 26 | 166 | 8.31 | 65.48 | 1.0072, 1.0296 |
| v0.5_a0.5 | 152 | 7 | 3 | 123 | 9.03 | 43.89 | 1.0102, 1.0304 |

On Ruckig's path, TOPPRA3 solves 99% of the small states and 80 to 90% of the
large ones, and its trajectories are within 0.4 to 1% of Ruckig's durations.
Ruckig's own durations are the optimum for these limits, and the path came
from 2% lower limits. Ruckig is 1,000 times faster when joint limits are all
there is. Retiming its path is worth it when the move also has to meet
torque, tool or other path constraints that Ruckig cannot express.

The remaining failures on Ruckig's path are of two kinds. Ruckig must brake
from some of the large start states, which breaks its limits for a moment, so
no timing on that path meets them. Others are feasible but stopped early: with
the early stop off, three of the failures checked (`v0.1` problems 87 and 133,
`v0.3` problem 198) solve in 170 to 500 ms. Starting the jerk refinement from
the path's own timing ($x = 1$, $a = 0$) instead of the second-order profile
would avoid that.

Full tables, including failure reasons: [summary](results/xeon-2.3ghz/summary.md).
Raw data: [results.csv.gz](results/xeon-2.3ghz/results.csv.gz).

## Reproduce

```sh
git -C ../vegam-topp3-dev checkout claude/project-thread-joooqn
git clone https://github.com/pantor/ruckig.git /tmp/ruckig && git -C /tmp/ruckig checkout 4b30fdc
cmake -S benchmarks/state-to-state -B build/state-to-state -G Ninja \
  -DVEGAM_SOURCE_DIR=$PWD/../vegam-topp3-dev -DRUCKIG_SOURCE_DIR=/tmp/ruckig
cmake --build build/state-to-state
build/state-to-state/state_to_state 200 3 > results.csv
python3 benchmarks/state-to-state/summarize.py results.csv
```
