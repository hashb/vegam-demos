"""Compare Python-facing TOPPRA implementations from identical input paths."""

# Set thread limits before importing NumPy or either solver.
# ruff: noqa: E402
import argparse
import csv
import os
import random
from pathlib import Path
from statistics import median
from time import perf_counter_ns

for key in ("OPENBLAS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS"):
    os.environ[key] = "1"

import numpy as np
import toppra
from toppra.cpp import toppra_int as cpp

import vegam
import vegam.compat.toppra as compat

ENGINES = ("vegam", "toppra_python", "toppra_cpp")
OUTPUTS = {"speeds": None, "constant": "ParametrizeConstAccel", "cubic": "ParametrizeSpline"}


def inputs(seed, span):
    rng = np.random.default_rng(seed)
    ss = np.linspace(0, span, 7)
    q = rng.standard_normal((7, 6))
    v = rng.uniform(0.5, 2, 6)
    a = rng.uniform(1, 5, 6)
    path = toppra.SplineInterpolator(ss, q)
    coeffs = list(path.cspl.c.transpose(1, 0, 2))
    paths = {
        "vegam": vegam.PiecewisePolyPath(coeffs, ss),
        "toppra_python": path,
        "toppra_cpp": cpp.PiecewisePolyPath(coeffs, ss),
    }
    sample = np.linspace(0, span, 301)
    for order in (0, 1, 2):
        for other in paths.values():
            np.testing.assert_allclose(other(sample, order), path(sample, order), atol=1e-10)
    return paths, np.column_stack((-v, v)), np.column_stack((-a, a))


def run(engine, path, v, a, output):
    if engine == "toppra_cpp":
        velocity = cpp.LinearJointVelocity(v[:, 0], v[:, 1])
        acceleration = cpp.LinearJointAcceleration(a[:, 0], a[:, 1])
        acceleration.discretizationType = cpp.DiscretizationType.Interpolation
        solver = cpp.TOPPRA([velocity, acceleration], path)
        solver.setGridpoints(path.proposeGridpoints(1e-3, 100, 0.05, 100))
        if solver.computePathParametrization(0, 0) != cpp.ReturnCode.OK:
            raise RuntimeError("C++ solve failed")
        data = solver.parametrizationData
        if output is None:
            return solver, np.sqrt(data.parametrization)
        return solver, getattr(cpp, output)(path, data.gridpoints, data.parametrization)

    api = compat if engine == "vegam" else toppra
    velocity = api.constraint.JointVelocityConstraint(v)
    acceleration = api.constraint.JointAccelerationConstraint(
        a, discretization_scheme=api.constraint.DiscretizationType.Interpolation
    )
    solver = api.algorithm.TOPPRA([velocity, acceleration], path, parametrizer=output, solver_wrapper="seidel")
    if output is None:
        return solver, solver.compute_parameterization(0, 0)[1]
    return solver, solver.compute_trajectory(0, 0)


def check(paths, v, a, output):
    results = {}
    for engine, path in paths.items():
        solver, result = run(engine, path, v, a, output)
        if result is None:
            raise RuntimeError(f"{engine} failed")
        if engine == "toppra_cpp":
            data = solver.parametrizationData
            grid, speeds = data.gridpoints, np.sqrt(data.parametrization)
            if output and not result.validate():
                raise RuntimeError("Invalid C++ trajectory")
        else:
            grid, speeds = solver.problem_data.gridpoints, solver.problem_data.sd_vec
        if engine == "vegam" and (solver.limit_enforcement.enabled or solver.limit_enforcement.grid_refinements):
            raise RuntimeError("Unexpected enforcement or refinement")
        if output is None:
            np.testing.assert_array_equal(speeds, result)
        results[engine] = grid, speeds, result
    grid0, speeds0, traj0 = results["vegam"]
    metrics = {}
    for engine, (grid, speeds, traj) in results.items():
        np.testing.assert_array_equal(grid, grid0)
        np.testing.assert_allclose(speeds, speeds0, atol=1e-5, rtol=0)
        row = {"points": len(grid), "max_speed_error": float(np.max(abs(speeds - speeds0)))}
        if output:
            u = np.linspace(0, 1, 2001)
            samples = traj(u * traj.duration)
            reference = traj0(u * traj0.duration)
            np.testing.assert_allclose(traj.duration, traj0.duration, rtol=1e-5, atol=0)
            np.testing.assert_allclose(samples, reference, atol=2e-4, rtol=0)
            row.update(
                duration_s=traj.duration,
                relative_duration_error=abs(traj.duration / traj0.duration - 1),
                max_position_error=float(np.max(abs(samples - reference))),
            )
        metrics[engine] = row
    return metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reps", type=int, default=100)
    parser.add_argument("--warmups", type=int, default=5)
    parser.add_argument("--directory", type=Path, default=Path("build/toppra"))
    args = parser.parse_args()
    if args.reps < 1 or args.warmups < 0:
        parser.error("--reps must be positive and --warmups must be nonnegative")
    print("C++ extension", cpp.__file__)
    args.directory.mkdir(parents=True, exist_ok=True)
    cases = {(span, seed): inputs(seed, span) for span in (1, 10) for seed in range(4)}
    checks = {}
    for key, case in cases.items():
        for mode, output in OUTPUTS.items():
            checks[key, mode] = check(*case, output)
        print("Validated", key, checks[key, "cubic"]["toppra_python"], flush=True)

    rng = random.Random(891)
    summary = []
    with (args.directory / "samples.csv").open("w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(["span", "seed", "output", "engine", "repetition", "elapsed_ns"])
        for key, (paths, v, a) in cases.items():
            jobs = [(mode, engine) for mode in OUTPUTS for engine in ENGINES]
            samples = {job: [] for job in jobs}
            for rep in range(-args.warmups, args.reps):
                rng.shuffle(jobs)
                for mode, engine in jobs:
                    path, output = paths[engine], OUTPUTS[mode]
                    start = perf_counter_ns()
                    solver, result = run(engine, path, v, a, output)
                    elapsed = perf_counter_ns() - start
                    if result is None:
                        raise RuntimeError("Missing result")
                    del result, solver
                    if rep >= 0:
                        samples[mode, engine].append(elapsed / 1e6)
                        writer.writerow([*key, mode, engine, rep, elapsed])
            f.flush()
            for (mode, engine), values in samples.items():
                summary.append(
                    dict(
                        span=key[0],
                        seed=key[1],
                        output=mode,
                        engine=engine,
                        median_ms=median(values),
                        p10_ms=np.percentile(values, 10),
                        p90_ms=np.percentile(values, 90),
                        **checks[key, mode][engine],
                    )
                )
            print("Timed", key, flush=True)
    with (args.directory / "summary.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, list(dict.fromkeys(k for row in summary for k in row)), lineterminator="\n")
        writer.writeheader()
        writer.writerows(summary)
    print("Median of path medians (ms)", ENGINES)
    for mode in OUTPUTS:
        print(
            mode,
            [
                median(row["median_ms"] for row in summary if row["output"] == mode and row["engine"] == e)
                for e in ENGINES
            ],
        )


if __name__ == "__main__":
    main()
