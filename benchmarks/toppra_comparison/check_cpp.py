"""Save a C++ reference run or compare a second build against it."""

import argparse
from pathlib import Path

from compare import OUTPUTS, cpp, inputs, np, run


def profiles():
    for span in (1, 10):
        for seed in range(4):
            paths, v, a = inputs(seed, span)
            for mode, output in OUTPUTS.items():
                solver, result = run("toppra_cpp", paths["toppra_cpp"], v, a, output)
                key = f"{span}_{seed}_{mode}"
                data = solver.parametrizationData
                yield key + "_grid", data.gridpoints.copy()
                yield key + "_speed", np.sqrt(data.parametrization)
                if output:
                    yield key + "_times", result.getTimes()
                    # Sample inside the intervals to avoid endpoint rounding.
                    times = (np.arange(2001) + 0.5) / 2001 * result.duration
                    for order in (0, 1, 2):
                        yield f"{key}_d{order}", result(times, order)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("--save", action="store_true", help="Write the unpatched profiles first")
    args = parser.parse_args()
    print("C++ extension", cpp.__file__)
    if args.save:
        args.reference.parent.mkdir(parents=True, exist_ok=True)
        with args.reference.open("wb") as f:
            np.savez(f, **dict(profiles()))
        return

    peak = {}
    with np.load(args.reference) as reference:
        for key, values in profiles():
            quantity = key.rsplit("_", 1)[1]
            baseline = reference[key]
            if quantity == "grid":
                np.testing.assert_array_equal(values, baseline)
            else:
                np.testing.assert_allclose(values, baseline, rtol=1e-9, atol=1e-9)
            peak[quantity] = max(peak.get(quantity, 0), float(np.max(np.abs(values - baseline))))
    print("Maximum absolute differences", peak)


if __name__ == "__main__":
    main()
