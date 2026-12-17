# Benchmark: vegam vs Ruckig and TOPPRA

This comparison follows the layout of [Ruckig's benchmark page](https://docs.ruckig.com/benchmark.html):
state-to-state trajectories against Ruckig, and trajectories through intermediate waypoints
against TOPPRA. The measured libraries are vegam
[`7d4a501`](https://github.com/hashb/vegam-topp3-dev/commit/7d4a5019f378b634882c69c156026c99800fba34),
Ruckig Community 0.19.6
([`4b30fdc`](https://github.com/pantor/ruckig/commit/4b30fdc917360740092b6a07baa263876d9ba15d)),
TOPPRA C++ 0.6.11 and TOPPRA Python 0.6.11 from PyPI. All of them run in a single process on
one core. The results below come from a 4-core Intel Xeon at 2.30 GHz in a cloud container, so
compare the libraries with each other rather than with the M4 Max numbers elsewhere in this
repository.

## State-to-state trajectories

![Computation time and trajectory duration for vegam and Ruckig](results/xeon-2.3ghz/state_to_state.png)

Each DoF count gets 1,000 random rest-to-rest moves drawn from Ruckig's own benchmark
distribution
([`test/benchmark_target.cpp`](https://github.com/pantor/ruckig/blob/4b30fdc917360740092b6a07baa263876d9ba15d/test/benchmark_target.cpp)):
positions are drawn from N(0, 4²), and velocity, acceleration and jerk limits from
U(0.1, 12). Ruckig's benchmark also randomizes the start and target velocity and
acceleration. vegam only plans rest-to-rest motion, so both are zero here.

| Method | What it computes |
|---|---|
| **Ruckig** | Default time synchronization. Each joint follows its own profile, which gives the time-optimal duration for per-joint limits. |
| **Ruckig straight line** | One Ruckig DoF for the path parameter of the straight line between the two poses, with the tightest per-joint limit on each derivative. This is the exact time optimum on that line. |
| **vegam TOPPRA3** | `vegam::plan` with default options on the same straight line. |
| **vegam WaypointSolver** | The experimental `WaypointSolver` with only the two poses. Like Ruckig, it chooses the motion between them. |

At 6 DoF:

| Method | Mean (µs) | Worst (µs) | Duration vs reference, median | Duration vs reference, worst |
|---|---:|---:|---:|---:|
| Ruckig | **11.3** | **51** | reference | reference |
| Ruckig straight line | 1.4 | 20 | +0.6% vs Ruckig | +30% vs Ruckig |
| vegam WaypointSolver | 511 | 1,268 | +2.5% vs Ruckig | +21% vs Ruckig |
| vegam TOPPRA3 | 4,367 | 8,904 | +0.2% vs straight line | +0.6% vs straight line |

- **On its own problem, Ruckig is about 45 times faster than WaypointSolver and 400 times faster than TOPPRA3.** It solves the state-to-state
  problem in closed form, while vegam solves discretized optimization problems. Ruckig's
  times rise from 1.8 µs at 1 DoF to about 10 µs at 4–7 DoF. vegam's TOPPRA3 time stays between 2.9 and
  4.4 ms across DoF counts because the work scales with the grid, not the joint count.
- **On the same straight line, TOPPRA3 is within 0.2% of the exact optimum** (median; the
  worst of 7,000 moves is +1.2%). The median gap is the same at every DoF count. That is
  consistent with TOPPRA3's default 0.5% margin on third-order limits, which leaves peak
  sampled jerk at 99.5% of the limit.
- **Following a straight line costs time.** The median cost is at most 1%, but a move can take up to 31%
  longer than Ruckig when one joint limits velocity and another limits acceleration. That cost
  belongs to the path, not the solver.
- **WaypointSolver chooses the motion itself, like Ruckig, but it is not time-optimal.** Its
  median gap to Ruckig grows from 0.7% at 1 DoF to 3.9% at 7 DoF, and its worst case is about
  +21% at every DoF count. With only two poses it has 12 cubic pieces, which cannot
  reproduce Ruckig's bang-bang jerk profile.

Every method had a 100% success rate and stayed within the velocity, acceleration and jerk limits at 2,001
sampled times per trajectory (vegam's sampled acceleration peaks reach 1.0001×).

## Trajectories with intermediate waypoints

![Computation time, trajectory duration and limit overshoot for vegam and TOPPRA](results/xeon-2.3ghz/waypoints.png)

Ruckig compares its waypoint mode against TOPPRA. Ruckig Community computes intermediate
waypoints only through its cloud API, which this container could not reach, so this section compares
vegam with TOPPRA. As on Ruckig's page, the jerk limit for vegam's jerk-limited solvers is high
but finite (1,000 rad/s³), because TOPPRA has no jerk constraint.

Each waypoint count gets 50 random sets, with poses uniform in ±1.5 rad and per-joint limits
v ∈ U(1, 3) rad/s and a ∈ U(3, 10) rad/s². TOPPRA and vegam's `plan` share the same path: a clamped
cubic spline through the poses at uniform path positions on [0, 1]. Each library runs with
its defaults, which differ in an important way:

| Method | Grid | Output | Limit checks |
|---|---|---|---|
| **TOPPRA Python** | Proposed by TOPPRA, 100–2,400 points | Cubic spline | None |
| **TOPPRA C++** | `proposeGridpoints()` defaults, 101 points in every run here | Constant acceleration | None |
| **vegam TOPPRA (TOPPRA grid)** | TOPPRA C++'s 101 points | vegam default | Off: the same work as TOPPRA C++ |
| **vegam TOPPRA** | Proposed by vegam, 100–7,300 points | vegam default | On: checks the continuous output and re-solves locally |
| **vegam TOPPRA3** | Proposed by vegam, 60–480 points | vegam default | On, plus 1,000 rad/s³ jerk |
| **vegam WaypointSolver** | None: it chooses the motion between the poses | Cubic in time | Verified per polynomial piece |

At 6 DoF and 12 waypoints:

| Method | Median (ms) | Duration vs TOPPRA Python | Worst sampled overshoot |
|---|---:|---:|---:|
| TOPPRA Python | 24.8 | reference | 17% |
| TOPPRA C++ | 0.37 | +2.4% | 13% |
| vegam TOPPRA (TOPPRA grid) | **0.23** | +2.4% | 13% |
| vegam TOPPRA | 16.0 | −0.2% | 0.01% |
| vegam TOPPRA3 | 11.7 | +0.2% | 0.01% |
| vegam WaypointSolver | 84.9 | **−4.3%** | 0% |

- **For the same work, vegam is 1.5–1.9 times faster than TOPPRA C++** (medians of 0.14–0.24 ms vs
  0.21–0.40 ms at 6 DoF) and returns identical durations. TOPPRA C++ failed 1–3 of the 50
  inputs at 32 waypoints. vegam solved all of them on the same grid.
- **TOPPRA's defaults overshoot the limits.** TOPPRA C++'s 101 points do not scale with path length,
  so its sampled peaks reach 1.5–1.6× the limits at 32 waypoints. TOPPRA Python's
  spline output exceeds the acceleration limit by 12–25% at every waypoint count.
- **vegam's defaults stay within the limits and are still 1.5–3 times faster than TOPPRA Python.** Limit
  enforcement and the finer grid account for the difference from the 0.2 ms matched-grid
  time. Durations land within ±1% of TOPPRA Python.
- **WaypointSolver is vegam's analogue of Ruckig's waypoint mode.** Because it also chooses the motion
  between waypoints, its trajectories are 4–4.5% shorter than TOPPRA's from 12 waypoints up
  (Ruckig reports 10–20% against TOPPRA with its waypoint mode). It costs much more
  compute, from 0.5 ms at 2 waypoints to 0.64 s at 32. With two or three waypoints it is longer
  than TOPPRA, as in the state-to-state section.

[3 and 7 DoF](results/xeon-2.3ghz/summary_waypoints.csv) show the same pattern.

## What is timed

- **Ruckig:** `Ruckig::calculate` only, like Ruckig's benchmark. Ruckig runs 1,000 warm-up
  moves before the recorded ones.
- **vegam `plan`:** building the path, the constraints and the output trajectory.
- **WaypointSolver:** `WaypointSolver::solve`.
- **TOPPRA C++:** the spline path, constraints, grid proposal, solve and `ConstAccel` construction.
  The matched-grid vegam run receives TOPPRA's grid for free.
- **TOPPRA Python:** `SplineInterpolator`, constraints, `TOPPRA(..., solver_wrapper="seidel")` and
  `compute_trajectory()`, after five warm-up solves, with BLAS limited to one thread.

Limit checks, sampling and plotting run outside the timer. Overshoot is the largest ratio of
|q̇| or |q̈| to its limit at 2,001 evenly spaced times, so it cannot prove continuous
compliance.

## Reproduce

```sh
make bench-compare          # full run, about 5 minutes after the build
make bench-compare-quick    # a few inputs per case, to check the setup
```

[`scripts/bench_compare.sh`](../../scripts/bench_compare.sh) exports the pinned commits of vegam,
Ruckig and TOPPRA, fetching them if no sibling clone has them. It then builds
[`compare.cpp`](compare.cpp), runs [`toppra_python.py`](toppra_python.py) on the same waypoint
sets and draws the plots with [`report.py`](report.py) under `build/compare/results/`. Set
`BENCH_MACHINE` to label the plots. To redraw the published plots, run
`python report.py results/xeon-2.3ghz`, which reads the gzipped trial CSVs.

The suite uses [Apache 2.0](../LICENSE) with [attribution](../NOTICE).
