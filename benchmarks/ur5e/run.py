"""Benchmark continuous UR5e trajectories through 2 ms joint position samples."""

# Set thread limits before importing the numerical libraries.
# ruff: noqa: E402
import argparse
import multiprocessing
import os
import random
import sys
from concurrent.futures import ProcessPoolExecutor
from contextlib import ExitStack
from pathlib import Path
from time import perf_counter_ns

for variable in ("OPENBLAS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS"):
    os.environ[variable] = "1"

import numpy as np
import toppra
from report import STYLES, summarize, write_csv
from toppra.constraint.linear_constraint import canlinear_colloc_to_interpolate
from workload import ACCELERATION, CASES, KNOTS, VELOCITY, coefficients, sample_times, scale, waypoints

import vegam.compat.toppra as compat
import vegam.constraint

ENGINES = tuple(STYLES)
OUTPUTS = {"cubic": "ParametrizeSpline", "constant": "ParametrizeConstAccel"}
DEFAULT_GRIDS = [41, 81, 161, 321, 481, 641, 801]
PATHS = {case: waypoints(case) for case in CASES}


def load_cpp(directory):
    # Each build exports the same pybind11 classes, so load each in its own process.
    global cpp, ur5e_constraints
    sys.path.insert(0, str(directory))
    import toppra_int as cpp
    import ur5e_constraints

    for module in (cpp, ur5e_constraints):
        if Path(module.__file__).resolve().parent != directory:
            raise ImportError(f"Expected {module.__name__} in {directory}")
    print("Loaded", cpp.__file__, flush=True)


def linear_params(a, b, xmax):
    identity = np.eye(6)
    bounds = np.column_stack((np.zeros_like(xmax), xmax))
    return a, b, np.zeros_like(a), np.vstack((identity, -identity)), np.full(12, ACCELERATION), None, bounds


class VegamLimits(vegam.constraint.LinearConstraint):
    def __init__(self, a, b, xmax):
        super().__init__(nb_constraints=12, nb_variables=6, constant_f=True, has_xbound=True)
        self.params = linear_params(a, b, xmax)

    def compute_constraint_params(self, path, gridpoints):
        return self.params


class PythonLimits(toppra.constraint.LinearConstraint):
    def __init__(self, a, b, xmax):
        super().__init__()
        self.dof = 6
        self.identical = True
        self.set_discretization_type(toppra.constraint.DiscretizationType.Interpolation)
        self.params = linear_params(a, b, xmax)

    def compute_constraint_params(self, path, gridpoints):
        return canlinear_colloc_to_interpolate(*self.params, gridpoints, identical=True)


def prepare(api, way, points):
    grid = np.linspace(0, 1, points)
    if api in (compat, toppra):
        path = api.SplineInterpolator(KNOTS, way, bc_type="natural")
        limits = VegamLimits if api is compat else PythonLimits
        constraint = limits(*coefficients(path, grid))
        solver = api.algorithm.TOPPRA([constraint], path, gridpoints=grid, solver_wrapper="seidel")
    else:
        bc = cpp.BoundaryCond("natural")
        path = cpp.PiecewisePolyPath.CubicSpline(way, KNOTS, [bc, bc])
        a, b, xmax = coefficients(path, grid)
        limits = ur5e_constraints.JointLimits(a.T, b.T, xmax, ACCELERATION)
        solver = cpp.TOPPRA([limits], path)
        solver.setGridpoints(grid)
    return path, solver


def solve(api, solver):
    if api in (compat, toppra):
        speeds = solver.compute_parameterization(0, 0)[1]
        if speeds is None:
            raise RuntimeError(f"{api.__name__} solve failed")
        return solver.problem_data.gridpoints, speeds
    if solver.computePathParametrization(0, 0) != cpp.ReturnCode.OK:
        raise RuntimeError("TOPPRA C++ solve failed")
    data = solver.parametrizationData
    return data.gridpoints, data.parametrization  # C++ constructors take squared speeds.


def trial(engine, case, output, points, check=False):
    if engine == "vegam":
        api = compat
    elif engine == "toppra_python":
        api = toppra
    else:
        api = cpp
    constructor = getattr(api, OUTPUTS[output])
    way = PATHS[case]
    t0 = perf_counter_ns()
    path, solver = prepare(api, way, points)
    t1 = perf_counter_ns()
    grid, profile = solve(api, solver)
    t2 = perf_counter_ns()
    trajectory = constructor(path, grid, profile)
    duration = float(trajectory.duration)
    t3 = perf_counter_ns()
    times = sample_times(duration)
    positions = trajectory(times)
    t4 = perf_counter_ns()

    if check:
        np.testing.assert_array_equal(grid, np.linspace(0, 1, points))
        if api is compat and (solver.limit_enforcement.enabled or solver.limit_enforcement.grid_refinements):
            raise ValueError("Unexpected enforcement or refinement")
        if api not in (compat, toppra) and not trajectory.validate():
            raise ValueError("Invalid C++ trajectory")
        if positions.shape != (len(times), 6) or not np.isfinite(positions).all():
            raise ValueError(f"Invalid sampled positions for {engine} at {points} grid points")
        np.testing.assert_allclose(positions[[0, -1]], way[[0, -1]], atol=1e-9, rtol=0)
        speeds = profile if api in (compat, toppra) else np.sqrt(profile)
        np.testing.assert_allclose(speeds[[0, -1]], 0, atol=1e-8)
        if not np.isfinite(speeds).all() or not np.all(speeds[1:-1] > 0):
            raise ValueError("Unexpected interior stop")
        phases = np.linspace(0, 1, 1001)
        # Quality diagnostics are outside the timer. Use the solved schedule
        # for the requested scale, since the cubic fit has no exact inverse s(t).
        schedule = compat.ParametrizeConstAccel(path, grid, speeds) if api is compat else None
        ratios = {}
        if schedule is not None:
            fraction = scale(schedule.eval_path_position(times)[0])[:, None]
            ratios = dict(
                peak_velocity_ratio=float(np.max(np.abs(trajectory(times, 1)) / (VELOCITY * fraction))),
                peak_acceleration_ratio=float(np.max(np.abs(trajectory(times, 2)) / (ACCELERATION * fraction))),
            )
        return (speeds, duration, trajectory(phases * duration), path(phases)), ratios
    return dict(
        case=case,
        engine=engine,
        output=output,
        grid_points=len(grid),
        samples=len(times),
        duration_s=duration,
        preprocessing_ms=(t1 - t0) / 1e6,
        solving_ms=(t3 - t1) / 1e6,
        parameterization_ms=(t2 - t1) / 1e6,
        construction_ms=(t3 - t2) / 1e6,
        postprocessing_ms=(t4 - t3) / 1e6,
        compute_ms=(t4 - t0) / 1e6,
    )


def measure(workers, args):
    def call(engine, *params):
        return workers[engine].submit(trial, engine, *params).result()

    rng = random.Random(891)
    rows, checks = [], []
    for output in args.outputs:
        for points in sorted(args.grid_points):
            for case in CASES:
                key = case, output, points
                ref, ratios = call("vegam", *key, True)
                errors = np.zeros(4)
                for engine in ENGINES[1:]:
                    actual, _ = call(engine, *key, True)
                    errors = np.maximum(errors, [np.max(np.abs(a - b)) for a, b in zip(actual, ref, strict=True)])
                    for x, y, tol in zip(actual, ref, (1e-5, 1e-5, 1e-5, 1e-10), strict=True):
                        np.testing.assert_allclose(x, y, atol=tol, rtol=0, err_msg=f"{engine} {key}")
                checks.append(
                    dict(
                        case=case,
                        output=output,
                        grid_points=points,
                        max_speed_diff=errors[0],
                        max_duration_diff_s=errors[1],
                        max_position_diff_rad=errors[2],
                        max_path_diff_rad=errors[3],
                        **ratios,
                    )
                )
                jobs = list(ENGINES)
                for rep in range(-args.warmups, args.reps):
                    rng.shuffle(jobs)
                    for engine in jobs:
                        row = call(engine, *key)
                        if rep >= 0:
                            rows.append(dict(repetition=rep, **row))
            print(f"Validated and measured {output}, {points} grid points", flush=True)
    return rows, checks


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--grid-points", nargs="+", type=int, default=DEFAULT_GRIDS)
    parser.add_argument("--outputs", nargs="+", choices=list(OUTPUTS), default=list(OUTPUTS))
    parser.add_argument("--reps", type=int, default=20)
    parser.add_argument("--warmups", type=int, default=3)
    parser.add_argument("--stock", type=Path, default=Path("build/stock"))
    parser.add_argument("--optimized", type=Path, default=Path("build/optimized"))
    parser.add_argument("--directory", type=Path, default=Path("build/ur5e"))
    args = parser.parse_args()
    if args.reps < 1 or args.warmups < 0 or min(args.grid_points) < 3:
        parser.error("Use positive reps, nonnegative warmups and at least 3 grid points")
    if len(set(args.grid_points)) != len(args.grid_points) or len(set(args.outputs)) != len(args.outputs):
        parser.error("Use distinct grid sizes and outputs")
    if args.stock.resolve() == args.optimized.resolve():
        parser.error("The two C++ builds must be separate")
    with ExitStack() as stack:
        workers = {}
        builds = {"toppra_cpp": args.stock, "toppra_cpp_optimized": args.optimized}
        for engine in ENGINES:
            directory = builds.get(engine)
            pool = ProcessPoolExecutor(
                1,
                mp_context=multiprocessing.get_context("spawn"),
                initializer=load_cpp if directory else None,
                initargs=(directory.resolve(),) if directory else (),
            )
            workers[engine] = stack.enter_context(pool)
        rows, checks = measure(workers, args)
    args.directory.mkdir(parents=True, exist_ok=True)
    write_csv(args.directory / "trials.csv", rows)
    write_csv(args.directory / "checks.csv", checks)
    summarize(args.directory)


if __name__ == "__main__":
    main()
