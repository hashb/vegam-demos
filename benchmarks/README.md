# vegam benchmarks

Start with the **[UR5e scaling report](ur5e/)**. Compare vegam, TOPPRA Python,
TOPPRA C++ and optimized TOPPRA C++ on three continuous paths with 2 ms position
sampling. Each report separates preprocessing, solving and postprocessing in
milliseconds and reports trajectory duration in seconds. See [cubic](ur5e/results/m4-max/cubic.png) and
[constant acceleration](ur5e/results/m4-max/constant.png).

The standalone studies below have their own workloads and units. Run commands
from the `vegam-demos` repository root, independently of the browser demos.

## C++ benchmarks

Use CMake 3.18 or later and a C++17 compiler. With a local
[vegam checkout](https://github.com/hashb/vegam-topp3-dev) that includes
`WaypointSolver`, run

```sh
cmake -S benchmarks -B build/benchmarks -DCMAKE_BUILD_TYPE=Release \
  -DVEGAM_SOURCE_DIR="$PWD/../vegam-topp3-dev"
cmake --build build/benchmarks --config Release --parallel
./build/benchmarks/vegam_benchmark 5
./build/benchmarks/vegam_benchmark_waypoints
```

For an installed vegam CMake package, replace `-DVEGAM_SOURCE_DIR=...` with
`-DCMAKE_PREFIX_PATH=/path/to/install`. Multi-configuration generators put the
executables in the `Release` subdirectory.

- [Solver timing](benchmark.cpp) compares TOPPRA and TOPPRA3 on random six-joint
  paths over different grid sizes. The optional argument sets the repetition count.
- [Waypoint timing](benchmark_waypoints.cpp) compares WaypointSolver and TOPPRA3
  on synthetic waypoint sets. It reports duration, solve time, jerk variation,
  waypoint error and sampled limit ratios as CSV.

Both run locally by default. To include Ruckig Cloud, install Ruckig with
`BUILD_CLOUD_CLIENT`, configure the benchmark with `-DVEGAM_BENCHMARK_RUCKIG=ON`
and pass `--cloud` to `vegam_benchmark_waypoints`. This sends synthetic waypoints
and joint limits to Ruckig's server.

## Python benchmarks

Install vegam in a Python 3.10+ environment with
`python -m pip install ../vegam-topp3-dev`. Each program accepts `--help`.

| Program | Measures |
|---|---|
| [Random paths](benchmark_random_paths.py) | Grid density, duration, solve time and limit ratios on random splines |
| [Blended paths](benchmark_blended_paths.py) | Blending, smoothing and stopping at waypoints |
| [Fixed-grid comparison](compare_toppra.py) | Python toppra, vegam TOPPRA and jerk-limited TOPPRA3 on a fixed grid. Requires Python toppra |
| [MotionBenchMaker](benchmark_motionbenchmaker.py) | Collision-free VAMP paths, optional torque constraints and result plots. See the script for extra dependencies and data preparation |
| [Earlier three-way runs](toppra_comparison/) | vegam and both toppra implementations with interpolation, identical inputs and matching outputs |

```sh
python benchmarks/benchmark_random_paths.py --problems 3
python benchmarks/benchmark_blended_paths.py --paths 1 --reps 1
python benchmarks/compare_toppra.py --paths 1 --reps 1
```

The benchmark suite uses [Apache 2.0](LICENSE) with [attribution](NOTICE).
The [experimental toppra patch](toppra_comparison/toppra-cpp.patch) uses the
[toppra MIT license](toppra_comparison/TOPPRA-LICENSE).
