# UR5e trajectory scaling

**vegam had the lowest median compute time at all seven grid sizes** in this
Apple M4 Max run. Each library solved the same three blended moves and returned
joint positions every 2 ms. The two plots separate cubic and constant-acceleration
output.

## Cubic spline

![Median compute time by grid size, trajectory durations and phase timings](results/m4-max/cubic.png)

At **321 grid points**, each row summarizes 60 trials. Compute times are in milliseconds.
Trajectory duration was 1.44633 s for Short, 1.77908 s for Reach and 1.95183 s
for Cross across all four libraries.

| Library | Preprocessing (ms) | Solving (ms) | Construction (ms) | Sampling (ms) | Total (ms) | Duration (s) |
|---|---:|---:|---:|---:|---:|---:|
| vegam | 0.085 | 0.173 | 0.013 | 0.013 | **0.283** | 1.779 |
| TOPPRA Python | 0.394 | 2.119 | 0.233 | 0.021 | 2.791 | 1.779 |
| TOPPRA C++ | 0.187 | 0.217 | 19.978 | 0.097 | 20.488 | 1.779 |
| [TOPPRA C++ (patched)](https://github.com/hashb/toppra/pull/5) | 0.090 | 0.212 | 0.038 | 0.043 | 0.385 | 1.779 |

The largest difference comes from constructing the cubic. At 801 grid points,
the baseline and patched C++ builds took 0.536 ms and 0.533 ms to compute
path speeds. Fitting the output spline took **285.708 ms vs 0.090 ms**.
The [patch](https://github.com/hashb/toppra/pull/5) replaces repeated
dense factorizations with one tridiagonal solve across joints and uses Horner's
method for evaluation.

## Constant acceleration

![Constant acceleration compute time, motion duration and phase timings](results/m4-max/constant.png)

| Library at 321 points | Preprocessing (ms) | Solving (ms) | Construction (ms) | Sampling (ms) | Total (ms) | Duration (s) |
|---|---:|---:|---:|---:|---:|---:|
| vegam | 0.052 | 0.154 | 0.002 | 0.012 | **0.222** | 1.779 |
| TOPPRA Python | 0.321 | 2.220 | 0.158 | 0.547 | 3.230 | 1.779 |
| TOPPRA C++ | 0.175 | 0.216 | 0.003 | 0.085 | 0.479 | 1.779 |
| [TOPPRA C++ (patched)](https://github.com/hashb/toppra/pull/5) | 0.072 | 0.213 | 0.002 | 0.045 | 0.332 | 1.779 |

## Reading the results

Grid sizes are controlled inputs. The lines connect measured medians on log
axes. Shading shows the 10th–90th percentile spread across repeats and paths.
The duration panel uses a linear vertical axis and one curve per path because
the libraries agree within 0.34 µs.

[Per-path results](results/m4-max/summary.csv) ·
[Pooled results](results/m4-max/scaling.csv) · [Agreement and limit checks](results/m4-max/checks.csv)

**Limit caveat.** Matching outputs can exceed the requested limits between grid
points. In a separate 2 ms derivative check on vegam's Reach move at 41 points,
peak acceleration reached 1.265× the local cap for cubic and 1.361× for constant
acceleration. At 801 points those ratios were 1.125× and 1.001×. These sampled
peaks use the solved path schedule to look up the local cap, an approximation
for the cubic fit. This benchmark measures compute cost without any corrective
retiming.

## What is timed

Each call starts with the same 41 six-joint waypoints and ends with an array of
joint positions. Compute times use wall-clock milliseconds. All four implementations run
through Python, including both C++ bindings.

| Phase | Included work |
|---|---|
| Preprocessing | Create the grid, fit the natural cubic input path, evaluate derivatives, form the scaled joint constraints and initialize the solver. |
| Solving | Compute the rest-to-rest speed profile (`parameterization_ms`). |
| Construction | Fit the cubic spline or construct the constant-acceleration trajectory (`construction_ms`). |
| Sampling | Create one time array and evaluate **positions only** in one batch every 2 ms from zero. Include the exact endpoint once, even when the last interval is shorter. |

The CSV also retains `solving_ms` for the combined solve and construction time.
`compute_ms` spans all four phases. `duration_s` is the time the robot would
take to execute the move. Solver setup deferred by a library until its solve
call counts toward solving. Compare totals when that distinction matters.

Each implementation has a persistent worker so the two C++ modules can share
a name. The runner executes one call at a time and shuffles the four libraries
each round with seed 891. Imports, worker communication, waypoint generation,
validation and plotting are outside the timer. For each path, output, grid and
library there are three warm-ups and 20 timed calls. Phase medians are computed
independently, so only the individual trial times add up exactly.

## Paths and limits

[Short, Cross and Reach](workload.py) differ in shoulder sweep, reach and wrist
rotation. Each is a single continuous solve. The first 20% of the path moves the
tool 12 cm down, and the last 20% moves it 12 cm up. Both legs use fixed
orientation and 30% of the joint limits (0.3π rad/s and 4.5 rad/s²).
The fast joint transfer uses π rad/s and 15 rad/s². Two smooth blends over
20–30% and 70–80% of the path ramp both limits and blend the movement without
stopping. Percentages refer to path coordinate, independent of elapsed time.

The waypoints use planar inverse kinematics with UR5e link lengths of 0.425 m
and 0.3922 m. The input spline approximates the straight legs within 0.033 mm
in a sampled forward-kinematics check. All seven uniform grids include all 41
waypoints. Each engine uses interpolation with the Seidel solver, fixed grids
and zero start and end speeds. Extra refinement and limit enforcement are off.

The C++ bindings lack a varying joint acceleration limit. All four runs therefore
form the same arrays with NumPy, evaluated from each library's own path.
For the local limit fraction f, use a = q′/f and b = q″/f. With x = (ds/dt)²
and u = d²s/dt², the constraints are |a·u + b·x| ≤ 15 per joint and
0 ≤ x ≤ (π / max |a|)² across joints. The [adapters](run.py) and
[C++ extension](constraints.cpp) pass these arrays to the libraries' own
interpolation and solver code. Both C++ builds use identical adapters.

Before timing, each engine must reproduce the grid, start and end positions,
and positive interior speeds. The runner checks paths, path speeds, durations
and joint positions against vegam. Paths and outputs are compared at 1,001
normalized points. Across both reports the largest duration difference was
below 0.34 µs and the largest position difference below 0.00000041 rad.

## Reproduce

From the demos repository root, with the [prerequisites](../#reproduce) installed, run

```sh
make bench-ur5e
```

The runner writes 3,360 trials, 42 agreement checks, per-path and pooled
summaries and both plots to `build/bench/results/ur5e/`. Use `make bench`
to include all five other studies or `make bench-plots` to redraw the
published plots without access to vegam.

The [build script](../../scripts/bench.sh) pins vegam at `0e7512c` and
builds both C++ variants in isolation. The baseline uses the
[trajectory bindings](https://github.com/hashb/toppra/pull/4) at `7a7bbca`.
[TOPPRA C++ (patched)](https://github.com/hashb/toppra/pull/5) at `125d6fc`
adds the spline changes on top of those bindings.

The recorded run used an Apple M4 Max, macOS 27.2.1 arm64, CPython 3.12.13,
Apple Clang 21, Eigen 3.4.0 and C++17 Release builds with `-O3 -DNDEBUG`.
The runner sets BLAS and OpenMP thread limits to one.

To customize a run after setup, pass options to the Python runner directly.

```sh
build/bench/env/bin/python benchmarks/ur5e/run.py \
  --stock build/bench/stock --optimized build/bench/patched \
  --outputs cubic --grid-points 41 81 --reps 1 --warmups 0
```
