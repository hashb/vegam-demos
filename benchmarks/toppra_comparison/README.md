# Earlier TOPPRA comparison

See the [UR5e report](../ur5e/) for current four-way timings including position
sampling. This earlier study used different paths, versions and timing boundaries.

The fastest implementation depends on the requested output. With an optimized
cubic fitter, toppra C++ built the cubic trajectory in **0.562 ms** compared
with **0.665 ms** for vegam. vegam was fastest for path speeds and
constant-acceleration trajectories.

These are medians in milliseconds per call from Python on an Apple M4 Max.
Each table comes from a separate run with all three implementations interleaved.
Compare columns within a table. The C++ solver and constraints stayed the same
in both runs.

## Optimized C++ experiment

| Work per call | vegam.compat.toppra | toppra Python | toppra C++ |
|---|---:|---:|---:|
| Grid, constraints, solver setup and path speeds | **0.263** | 8.602 | 0.508 |
| Same work through constant-acceleration output | **0.269** | 8.853 | 0.509 |
| Same work through cubic spline output | 0.665 | 8.933 | **0.562** |
| Cubic construction alone on a shared speed profile | 0.383 | 0.284 | **0.054** |

The [optional patch](toppra-cpp.patch) solves the tridiagonal spline system
once for all joints and uses Horner's method to evaluate polynomials without
copying the coefficient matrix. It applies to the bindings revision below.
The patch is separate from the bindings PR.

[Per-path results](results/m4-max-optimized/summary.csv) ·
[Raw timings](results/m4-max-optimized/samples.csv) ·
[Constructor timings](results/m4-max-optimized/spline_only.csv)

## Original C++ implementation with Python bindings

| Work per call | vegam.compat.toppra | toppra Python | toppra C++ |
|---|---:|---:|---:|
| Grid, constraints, solver setup and path speeds | **0.299** | 8.779 | 0.725 |
| Same work through constant-acceleration output | **0.307** | 9.043 | 0.730 |
| Same work through cubic spline output | **0.735** | 9.157 | 64.238 |
| Cubic construction alone on a shared speed profile | 0.430 | **0.398** | 63.850 |

The original [C++ fitter](https://github.com/hashb/toppra/blob/7a7bbcaa1a47c324964d4f013a1e21642edc9eac/cpp/src/toppra/geometric_path/piecewise_poly_path.cpp#L162-L167)
performs a dense QR factorization for each joint. The separate constructor
measurement shows where most of the time went.

[Per-path results](results/m4-max/summary.csv) ·
[Raw timings](results/m4-max/samples.csv) ·
[Constructor timings](results/m4-max/spline_only.csv)

## Method

- Four random paths (NumPy seeds 0–3), each on [0, 1] and [0, 10]. Each has
  seven six-joint waypoints drawn from a standard normal distribution, with
  symmetric velocity limits drawn uniformly from 0.5 to 2 and acceleration
  limits from 1 to 5. All engines use the same not-a-knot cubic coefficients.
- Rest-to-rest motion, interpolation discretization and automatic grids
  with error threshold 1e-3, maximum interval 0.05 and at least 100 points.
  Both toppra implementations use Seidel. vegam uses its compatibility defaults
  with continuous enforcement and adaptive refinement off. Limits may be
  exceeded between gridpoints.
- Each timed call starts from an existing path, creates new constraints and
  a solver, proposes its own grid and stops when the requested output is ready.
  Input preparation, validation, sampling and disposal of returned objects are
  outside the timer. The last row times just the constructor on one C++ profile,
  using ordinary speeds for Python APIs and squared speeds for C++.
- The scripts shuffle execution order each round. Each cell is the median
  of eight case medians. Each case has five warm-ups and 100 measured calls
  per implementation and output. Constructor trials use three warm-ups and
  25 calls. Raw times use nanoseconds. Summary times use milliseconds.
- All eight grids matched exactly (401–500 points). The largest relative
  duration difference from vegam was under 0.00078%. The scripts check positions
  at 2,001 normalized times. Comparing the two C++ builds directly, the maximum
  absolute changes in position, velocity and acceleration were below 1.6e-14,
  2.7e-13 and 4.8e-11 respectively.

## Reproduce

Measured December 16, 2026 on macOS 27.2.1 arm64, Apple M4 Max (14 CPU cores,
36 GiB), CPython 3.12.13 and Apple Clang 21. Both C++ cores used Eigen 3.4.0,
C++17 and Release builds with `-O3 -DNDEBUG`. The Python package uses its own
Cython build flags. The scripts limit BLAS and OpenMP to one thread.

From the demos repository root, use a fresh Python 3.12 environment, CMake,
Ninja and Eigen 3.4. Set `CMAKE_PREFIX_PATH` if Eigen is outside the usual
search paths. Use a dedicated toppra checkout for the optional patch.

```sh
SUITE="$PWD/benchmarks/toppra_comparison"
VEGAM="$PWD/build/vegam-src"
TOPPRA="$PWD/build/toppra-src"
git clone https://github.com/hashb/vegam-topp3-dev.git "$VEGAM"
git -C "$VEGAM" checkout 72ccf66fa24c75e723b158631f38cff4ff364be1
git clone https://github.com/hashb/toppra.git "$TOPPRA"
git -C "$TOPPRA" fetch origin refs/pull/4/head
git -C "$TOPPRA" checkout 7a7bbcaa1a47c324964d4f013a1e21642edc9eac

python -m pip install numpy==2.5.5 scipy==1.18.1 Cython==3.3.2 matplotlib setuptools wheel pybind11==3.0.1 nanobind==3.1.0 scikit-build-core==0.12.2
python -m pip install --no-build-isolation -e "$TOPPRA/python"
python -m pip install --no-build-isolation "$VEGAM" -Ccmake.build-type=Release -Ccmake.define.CMAKE_CXX_STANDARD=17
cmake -S "$TOPPRA/cpp" -B "$TOPPRA/cpp/build" -GNinja \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=17 -DBUILD_TESTING=OFF \
  -DBUILD_SHARED_LIBS=OFF -DPYTHON_BINDINGS=ON -DPYTHON_VERSION=3.12 \
  -DPython_EXECUTABLE="$(python -c 'import sys; print(sys.executable)')" \
  -Dpybind11_DIR="$(python -m pybind11 --cmakedir)"
cmake --build "$TOPPRA/cpp/build" --parallel
python "$SUITE/check_cpp.py" build/reference.npz --save
python "$SUITE/compare.py" --directory build/original
python "$SUITE/spline_only.py" --directory build/original
```

For the second run, apply the patch to that checkout and rebuild. The
[profile check](check_cpp.py) compares grids, speeds, knot times and joint
derivatives with the saved C++ reference before timing.

```sh
git -C "$TOPPRA" apply "$SUITE/toppra-cpp.patch"
cmake --build "$TOPPRA/cpp/build" --parallel
python "$SUITE/check_cpp.py" build/reference.npz
python "$SUITE/compare.py" --directory build/optimized
python "$SUITE/spline_only.py" --directory build/optimized
```

For a quick smoke test, pass `--reps 1 --warmups 0` to each timing script.
The C++ module requires [the trajectory bindings](https://github.com/hashb/toppra/pull/4).
