"""Time just the cubic output constructors on a common solved profile."""

import argparse
import csv
import random
from pathlib import Path
from statistics import median
from time import perf_counter_ns

from compare import ENGINES, compat, cpp, inputs, np, run, toppra


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reps", type=int, default=25)
    parser.add_argument("--warmups", type=int, default=3)
    parser.add_argument("--directory", type=Path, default=Path("build/toppra"))
    args = parser.parse_args()
    if args.reps < 1 or args.warmups < 0:
        parser.error("--reps must be positive and --warmups must be nonnegative")
    args.directory.mkdir(parents=True, exist_ok=True)
    rng = random.Random(325)
    paths_ms = {name: [] for name in ENGINES}
    with (args.directory / "spline_only.csv").open("w", newline="") as out:
        writer = csv.writer(out, lineterminator="\n")
        writer.writerow(["span", "seed", "engine", "repetition", "elapsed_ns"])
        for span in (1, 10):
            for seed in range(4):
                paths, v, a = inputs(seed, span)
                solver, speeds = run("toppra_cpp", paths["toppra_cpp"], v, a, None)
                data = solver.parametrizationData
                grid = data.gridpoints
                constructors = {
                    "vegam": (compat.ParametrizeSpline, speeds),
                    "toppra_python": (toppra.ParametrizeSpline, speeds),
                    "toppra_cpp": (cpp.ParametrizeSpline, data.parametrization),
                }
                sample = np.linspace(0.001, 0.999, 1001)
                ref = toppra.ParametrizeSpline(paths["toppra_python"], grid, speeds)
                for name, (constructor, values) in constructors.items():
                    traj = constructor(paths[name], grid, values)
                    np.testing.assert_allclose(traj.duration, ref.duration, rtol=1e-12)
                    np.testing.assert_allclose(traj(sample * traj.duration), ref(sample * ref.duration), atol=1e-10)
                timings = {engine: [] for engine in ENGINES}
                jobs = list(ENGINES)
                for rep in range(-args.warmups, args.reps):
                    rng.shuffle(jobs)
                    for name in jobs:
                        constructor, values = constructors[name]
                        path = paths[name]
                        start = perf_counter_ns()
                        result = constructor(path, grid, values)
                        elapsed = perf_counter_ns() - start
                        del result
                        if rep >= 0:
                            writer.writerow([span, seed, name, rep, elapsed])
                            timings[name].append(elapsed / 1e6)
                for name in jobs:
                    paths_ms[name].append(median(timings[name]))
    print({k: median(v) for k, v in paths_ms.items()})


if __name__ == "__main__":
    main()
