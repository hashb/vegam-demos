# vegam benchmarks

The [interactive gallery page](https://hashb.github.io/vegam-demos/benchmarks/)
loads the recorded [engine timings](ur5e/results/m4-max/scaling.csv) and
[scene summaries](results/m4-max/scene_retiming/summary.csv) directly.
To preview it locally, serve the repository root over HTTP and open `/benchmarks/`.

## Reproduce

From the demos repository root, run

```sh
make bench
```

This builds the engines, runs the four-way UR5e comparison and all five
studies, then writes CSVs and plots under `build/bench/results/`. The first
run downloads dependencies. Subsequent runs reuse the local build. The
published M4 Max data stays untouched. Timings will vary by machine.

| Command | Workload | Output under `build/bench/` |
|---|---|---|
| `make bench` | Full suite with the published settings | `results/` |
| `make bench-quick` | One trial per case, two UR5e grids and smaller input sets | `quick/` |
| `make bench-ur5e` | Only the full four-engine comparison, skipping VAMP | `results/ur5e/` |
| `make bench-plots` | Redraw all seven plots from the published CSVs | `plots/` |

On a system with Bash, **redrawing plots** requires only Make and [uv](https://docs.astral.sh/uv/).
**Collecting timings** also needs Git, curl, tar, CMake, a C++17 compiler
and read access to [vegam](https://github.com/hashb/vegam-topp3-dev).
Without Make, run `bash scripts/bench.sh` with `all`, `quick`, `ur5e` or `plots`.

The [script](../scripts/bench.sh) exports the pinned commits from sibling
Git repositories `../vegam-topp3-dev` and `../toppra` when available. Set
`VEGAM_SOURCE_DIR` or `TOPPRA_SOURCE_DIR` to use other local clones. Missing
commits are fetched from GitHub over SSH for private vegam and HTTPS for
TOPPRA. No checkout is switched or edited. The script provisions Python 3.12,
Eigen 3.4.0, the [two C++ builds](ur5e/#reproduce) and, for the full and
quick runs, VAMP 0.6.4 with the UR5 scene data.

## Interactive replay

The replay builds the UR5e transfers from [workload.py](ur5e/workload.py) in
JavaScript and displays the joint angles on the gallery's UR5 model.
Playback loops by default. Turn off **Loop** beside Play to stop at the end
of the current move. Pause or scrub to hold a pose, then press Play to resume.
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

The jerk comparison re-solves the [17 waypoints](web/bookshelf-small-16.json)
from the UR5 scene study (`bookshelf_small`, zero-based input 16, after VAMP
simplification and densification). Both solvers use the scene study's limits,
grid and 4,001 diagnostic samples. The largest TOPPRA acceleration step is
computed separately at the interior grid boundaries. The path is a C² spline,
so only the path acceleration changes abruptly. Multiplying that change by
the path tangent gives the joint acceleration step, independent of the jerk
plot's sampling rate. Run `node tests/benchmarks-smoke.mjs` from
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
The [UR5e comparison](ur5e/#what-is-timed) separates path-speed solving and
trajectory construction. The five standalone studies use the three phases below.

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

After `make bench-quick`, use the same environment to rerun a single study.

```sh
build/bench/env/bin/python benchmarks/run_study.py solver_scaling --bin-dir build/bench/native
build/bench/env/bin/python benchmarks/run_study.py grid_convergence --problems 10
```

The runner writes `summary.csv`, `report.png` and `trials.csv` to
`build/<study>/` by default. Use `--directory` to choose another folder,
`--reps` and `--warmups` to adjust repeats, or `--help` for study options.
Both solver scaling and waypoint quality use the native binaries.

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

The recorded scenes use the dataset’s **UR5** model. The script downloads
the [pinned VAMP resources](https://github.com/KavrakiLab/vamp/tree/7a5052da0565ac17825af217ea82978ad46b28f6/resources)
for UR5. To rerun the scene study after `make bench-quick`, use

```sh
build/bench/env/bin/python benchmarks/run_study.py scene_retiming \
  --vamp-resources build/bench/src/7a5052da0565ac17825af217ea82978ad46b28f6/resources
```

For Panda, download its problems archive too, convert it with
`problem_tar_to_pkl_json.py --robot panda` and pass the same flag to the
runner. Optional `--torque` needs Pinocchio and the robot's URDF from the
same VAMP resources directory. Use `--deviation` for another TOPPRA3 variant.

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

## State-to-state prototype

[`state-to-state/`](state-to-state/) measures a prototype of nonzero start and
end states (Ruckig-style current and target states) in TOPPRA and TOPPRA3,
against rest-to-rest and against Ruckig Community. It builds separately, with
its own instructions.

The suite uses [Apache 2.0](LICENSE) with [attribution](NOTICE).
