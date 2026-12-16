# vegam benchmarks

The [interactive gallery page](https://hashb.github.io/vegam-demos/benchmarks/)
loads the recorded [engine timings](ur5e/results/m4-max/scaling.csv) and
[scene summaries](results/m4-max/scene_retiming/summary.csv) directly.
To preview it locally, serve the repository root over HTTP and open `/benchmarks/`.

The replay builds the UR5e transfers from [workload.py](ur5e/workload.py) in
JavaScript and displays the joint angles on the gallery's UR5 model.
The live time covers one [WASM](../wasm/) solve on the current device.
TOPPRA uses constant acceleration with enforcement off. TOPPRA3 adds a
200 rad/s³ joint jerk limit and can refine the requested grid. Only the
recorded charts compare the four second-order implementations end to end.

The experimental **Waypoint Solver** runs in a worker using the same WASM
module. Its slider picks 5, 9, 11 (default), 21 or all 41 evenly spaced input
poses. It chooses both the motion between poses and their timing. The joint
limits are fixed at π rad/s, 15 rad/s² and 200 rad/s³ throughout the move,
without the reduced approach and departure limits of the grid-based runs.
The jerk plot shows the sampled, piecewise constant values as steps.

The jerk comparison re-solves the [seven waypoints](web/bookshelf-tall-8.json)
from the UR5 scene study (`bookshelf_tall`, zero-based input 8, after VAMP
simplification and densification). Both solvers use the scene study's limits,
grid and 4,001 diagnostic samples. Run `node tests/benchmarks-smoke.mjs` from
the repository root to check the replays against the recorded results.

Start with the **[UR5e comparison](ur5e/)** for matched cubic and constant-acceleration
trajectories across vegam, TOPPRA Python and two TOPPRA C++ builds.
The five studies below isolate different questions. All links show measured
results from the same Apple M4 Max.

| Study | Question | Results |
|---|---|---|
| [Solver scaling](solver_scaling.cpp) | How much time do jerk constraints and limit enforcement add as the grid grows? | [Plot](results/m4-max/solver_scaling/report.png) · [CSV](results/m4-max/solver_scaling/summary.csv) |
| [Waypoint quality](waypoint_quality.cpp) | How do WaypointSolver and TOPPRA3 compare on duration, waypoint error and jerk variation? | [Plot](results/m4-max/waypoint_quality/report.png) · [CSV](results/m4-max/waypoint_quality/summary.csv) |
| [Grid convergence](grid_convergence.py) | How many intervals per spline segment are needed for stable durations and small limit violations? | [Plot](results/m4-max/grid_convergence/report.png) · [CSV](results/m4-max/grid_convergence/summary.csv) |
| [Path blending](path_blending.py) | How much time does a blend save compared with stopping at every waypoint? | [Plot](results/m4-max/path_blending/report.png) · [CSV](results/m4-max/path_blending/summary.csv) |
| [Scene retiming](scene_retiming.py) | How often do trajectories from MotionBenchMaker paths pass collision and joint-limit checks? | [Plot](results/m4-max/scene_retiming/report.png) · [CSV](results/m4-max/scene_retiming/summary.csv) |

## Reading the reports

Each trial measures wall time in **milliseconds**. Motion duration is in **seconds**.

| Phase | Included work |
|---|---|
| Preprocessing | Build the path, grid, constraints and solver where exposed by the API. |
| Solving | Compute the trajectory, including construction and any setup internal to the solver. |
| Postprocessing | Create the time grid and sample joint positions every 2 ms, including the endpoint once. |

Input generation, scene planning, quality checks and plotting run outside the timer.
A single clock covers every segment of a stop-and-go motion. WaypointSolver takes
poses directly, so most of its work falls under solving.

The standalone reports use one warm-up and three timed calls per method and
input. Each group reports independent medians over completed calls and the
10th and 90th percentiles of total compute time. Only individual trial times
add up exactly. The CSV includes failed attempts in the rates and reports the
median and worst sampled peaks relative to the requested limits. Ratios above
one indicate sampled overshoot. Sampled checks cannot establish continuous
compliance.

## Run a study

Run commands from the demos repository root. Use Python 3.12, NumPy, Matplotlib
and a [vegam checkout](https://github.com/hashb/vegam-topp3-dev). For the recorded
build, see the [UR5e environment and pinned versions](ur5e/#reproduce).
The native targets need a C++17 compiler, CMake and Eigen 3.4.

```sh
VEGAM="$PWD/../vegam-topp3-dev"
python -m pip install numpy matplotlib "$VEGAM"
cmake -S benchmarks -B build/benchmarks -DCMAKE_BUILD_TYPE=Release -DVEGAM_SOURCE_DIR="$VEGAM"
cmake --build build/benchmarks --config Release --parallel

python benchmarks/run_study.py solver_scaling
python benchmarks/run_study.py waypoint_quality
python benchmarks/run_study.py grid_convergence
python benchmarks/run_study.py path_blending
```

Each command writes `summary.csv`, `report.png` and a local `trials.csv` under
`build/<study>/`. Only summaries and plots are checked in. Use `--directory`
to choose another output folder, `--reps` and `--warmups` to adjust repeats,
or `--help` for study options. To redraw a saved plot with just NumPy and Matplotlib.

```sh
python benchmarks/run_study.py grid_convergence --plot-only --directory benchmarks/results/m4-max/grid_convergence
```

For an installed vegam CMake package, replace `-DVEGAM_SOURCE_DIR=...` with
`-DCMAKE_PREFIX_PATH=/path/to/install`. Use `--bin-dir build/benchmarks/Release`
for multi-configuration generators. The C++ executables emit CSV to the runner.

### Workloads

- **Solver scaling** uses five seeded six-joint splines and 51, 101, 201 and 401
  requested grid points. TOPPRA and TOPPRA3 have enforcement off. The third
  series enables it for TOPPRA3. Success checks velocity and acceleration within
  1% at the 2 ms ticks.
- **Waypoint quality** uses ten wave and random cases with 2–7 joints and 4–12
  waypoints. The native check rejects pose errors above 1e-6 rad or sampled
  limit ratios above 1.0002. Lower normalized jerk variation means smoother
  changes. Optional Ruckig Cloud requires `BUILD_CLOUD_CLIENT`, CMake option
  `-DVEGAM_BENCHMARK_RUCKIG=ON` and `--cloud`. This sends synthetic waypoints
  and limits to Ruckig once per case and includes network time.
- **Grid convergence** uses 100 random splines at 5, 20 and 50 intervals per
  segment. Duration ratios use the finest requested density for each method
  and input. TOPPRA3 can refine its grid. Its success flag comes from the
  solver. Unenforced TOPPRA uses a 1% sampled velocity and acceleration tolerance.
- **Path blending** uses six paths per waypoint count. The heatmap shows
  percentage savings relative to the median stop-at-each-waypoint duration.
  Negative values mean longer motion. Success requires TOPPRA3 to report
  satisfied limits for every segment. The 40-waypoint set uses a smaller
  amplitude and omits the two line deviation cases.

### Scene retiming with VAMP

Use the [Python TOPPRA installation](ur5e/#reproduce) for the reference
implementation. Install VAMP with Eigen available to CMake. On Apple Silicon
the recorded run used native arm64 builds. Set `CMAKE_PREFIX_PATH` to the
Eigen install prefix if it is outside CMake's search path.

```sh
python -m pip install fire tqdm pyyaml vamp-planner==0.6.4 \
  -C 'cmake.define.VAMP_ROBOT_MODULES=ur5;panda' -C 'cmake.define.VAMP_ROBOT_STRUCTS=UR5;Panda'
git clone https://github.com/KavrakiLab/vamp.git build/vamp
git -C build/vamp checkout 7a5052da0565ac17825af217ea82978ad46b28f6
python build/vamp/resources/problem_tar_to_pkl_json.py --robot ur5
python benchmarks/run_study.py scene_retiming --vamp-resources build/vamp/resources
```

The recorded scenes use the dataset's **UR5** model. For Panda, convert
`--robot panda` and pass the same flag to the runner. Optional `--torque`
uses Pinocchio (`pip install pin`). Use `--deviation` for another TOPPRA3 variant.

The runner takes the first 20 problems in each of seven scene families.
Two inputs were invalid. Of the remaining 138, four had no collision-free
input spline after densification. These four count against each method's
pass rate. The 134 shared paths contribute timings. VAMP planning and
simplification are reported separately in `plan_ms`.

Both second-order solvers use constant acceleration. TOPPRA3 also constrains
jerk. The plot shows `common_pass_pct` for collision checks and a 1% tolerance
on velocity, acceleration and any enabled torque limits. The CSV's
`success_pct` additionally checks jerk. For constant acceleration, finite
differences across acceleration jumps depend on the diagnostic sampling
resolution. The default is 4,001 evenly spaced checks per trajectory.

The suite uses [Apache 2.0](LICENSE) with [attribution](NOTICE).
