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

| Library | Preprocessing (ms) | Solving (ms) | Postprocessing (ms) | Total (ms) | Duration (s) |
|---|---:|---:|---:|---:|---:|
| vegam | 0.085 | 0.187 | 0.013 | **0.283** | 1.779 |
| TOPPRA Python | 0.394 | 2.359 | 0.021 | 2.791 | 1.779 |
| TOPPRA C++ | 0.187 | 20.198 | 0.097 | 20.488 | 1.779 |
| TOPPRA C++ optimized | 0.090 | 0.249 | 0.043 | 0.385 | 1.779 |

The largest difference comes from constructing the cubic. At 801 grid points,
the baseline and optimized C++ builds took 0.536 ms and 0.533 ms to compute
path speeds. Fitting the output spline took **285.708 ms vs 0.090 ms**.
The [optimization](https://github.com/hashb/toppra/pull/5) replaces repeated
dense factorizations with one tridiagonal solve across joints and uses Horner's
method for evaluation.

## Constant acceleration

![Constant acceleration compute time, motion duration and phase timings](results/m4-max/constant.png)

| Library at 321 points | Preprocessing (ms) | Solving (ms) | Postprocessing (ms) | Total (ms) | Duration (s) |
|---|---:|---:|---:|---:|---:|
| vegam | 0.052 | 0.156 | 0.012 | **0.222** | 1.779 |
| TOPPRA Python | 0.321 | 2.377 | 0.547 | 3.230 | 1.779 |
| TOPPRA C++ | 0.175 | 0.219 | 0.085 | 0.479 | 1.779 |
| TOPPRA C++ optimized | 0.072 | 0.216 | 0.045 | 0.332 | 1.779 |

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
| Solving | Compute the rest-to-rest speed profile and construct the requested trajectory. The CSV splits this into `parametrization_ms` and `construction_ms`. |
| Postprocessing | Create one time array and evaluate **positions only** in one batch every 2 ms from zero. Include the exact endpoint once, even when the last interval is shorter. |

`compute_ms` spans all three phases. `duration_s` is the time the robot would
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

To redraw both figures from the committed CSV summaries, run the following
from the demos repository root with NumPy and Matplotlib installed.

```sh
python benchmarks/ur5e/report.py benchmarks/ur5e/results/m4-max
```

The recorded run used an Apple M4 Max, macOS 27.2.1 arm64, CPython 3.12.13,
Apple Clang 21, Eigen 3.4.0 and C++17 Release builds with `-O3 -DNDEBUG`.
The runner sets BLAS and OpenMP thread limits to one.

To collect new timings, use a clean Python 3.12 environment with CMake,
Ninja and Eigen 3.4 available. Set `CMAKE_PREFIX_PATH` if needed for Eigen.
Use fresh build directories. The two checkouts below isolate the
[bindings](https://github.com/hashb/toppra/pull/4) and the same bindings
with the [spline optimization](https://github.com/hashb/toppra/pull/5).

```sh
SUITE="$PWD/benchmarks/ur5e"
VEGAM="$PWD/build/vegam-src"
TOPPRA="$PWD/build/toppra-src"
OPT="$PWD/build/toppra-opt-src"

git clone https://github.com/hashb/vegam-topp3-dev.git "$VEGAM"
git -C "$VEGAM" checkout 0e7512c33421f58bdf36c08d92b256c519868ff5
git clone https://github.com/hashb/toppra.git "$TOPPRA"
git -C "$TOPPRA" fetch origin refs/pull/4/head refs/pull/5/head
git -C "$TOPPRA" checkout 7a7bbcaa1a47c324964d4f013a1e21642edc9eac
mkdir -p "$OPT"
git -C "$TOPPRA" archive HEAD | tar -x -C "$OPT"
OPT_COMMIT=122594d9161826dd56b9160ac29ccd3c94a4e498
git -C "$TOPPRA" diff "$OPT_COMMIT^" "$OPT_COMMIT" | patch -d "$OPT" -p1

python -m pip install numpy==2.5.5 scipy==1.18.1 Cython==3.3.2 matplotlib==3.11.2 \
  setuptools wheel pybind11==3.0.1 nanobind==3.1.0 scikit-build-core==0.12.2 pytest
python -m pip install --no-build-isolation -e "$TOPPRA/python"
python -m pip install --no-build-isolation "$VEGAM" -Ccmake.build-type=Release -Ccmake.define.CMAKE_CXX_STANDARD=17

build_toppra_variant() {
  cmake -S "$SUITE" -B "$1" -GNinja -DCMAKE_BUILD_TYPE=Release \
    -DTOPPRA_SOURCE_DIR="$2" -DPython_EXECUTABLE="$(python -c 'import sys; print(sys.executable)')" \
    -Dpybind11_DIR="$(python -m pybind11 --cmakedir)"
  cmake --build "$1" --parallel
}
build_toppra_variant build/stock "$TOPPRA"
build_toppra_variant build/optimized "$OPT"
python -m pytest -q benchmarks/ur5e
python benchmarks/ur5e/run.py --directory build/ur5e
```

The runner keeps individual timings in a local `trials.csv` alongside the
summaries, validation checks and plots. Git ignores the raw timings.

For a quick check, add `--reps 1 --warmups 0 --grid-points 41 81`.
Use `--outputs cubic` or `--outputs constant` for one trajectory type.
