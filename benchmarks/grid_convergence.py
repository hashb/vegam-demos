"""Effect of grid density on time, duration and sampled limit violations."""

from functools import partial

import numpy as np

from study import check_limits, measure


def options(parser):
    parser.add_argument("--dof", type=int, default=6)
    parser.add_argument("--waypoints", type=int, default=6)
    parser.add_argument(
        "--distribution",
        choices=("uniform", "normal"),
        default="normal",
        help="waypoints uniform in [-scale, scale] or standard normal * scale",
    )
    parser.add_argument("--scale", type=float, default=1.0)
    parser.add_argument("--vlim", type=float, default=2.0)
    parser.add_argument("--alim", type=float, default=5.0)
    parser.add_argument("--jlim", type=float, default=30.0)
    parser.add_argument("--problems", type=int, default=100)
    parser.add_argument("--first-seed", type=int, default=0)
    parser.add_argument(
        "--gridpoints-per-segment",
        nargs="+",
        default=["5", "20", "50"],
        help="gridpoint intervals per spline segment (N = value * (waypoints - 1)); "
        "'auto' uses vegam's gridpoint proposal",
    )
    parser.add_argument("--samples", type=int, default=20001)


def prepare(points, limits, density, jerk):
    import vegam
    from vegam import algorithm, constraint

    path = vegam.SplineInterpolator(points, np.linspace(0, 1, len(points)), bc_type="clamped")
    pcs = [constraint.JointVelocity(limits[0]), constraint.JointAcceleration(limits[1])]
    if density == "auto":  # the grid TOPPRA3 proposes, for both solvers
        grid = algorithm.TOPPRA3(path, pcs).gridpoints
    else:
        grid = np.linspace(0, 1, int(density) * (len(points) - 1) + 1)
    if jerk:
        options = vegam.PlanOptions(gridpoints=grid)
        return [algorithm.TOPPRA3(path, pcs + [constraint.JointJerk(limits[2])], options=options)]
    options = vegam.PlanOptions(gridpoints=grid, enforcement=vegam.LimitEnforcementOptions(max_iterations=0))
    return [algorithm.TOPPRA(path, pcs, options=options)]


def run(args):
    densities = args.gridpoints_per_segment
    if any(d != "auto" and (not d.isdigit() or int(d) < 1) for d in densities):
        raise ValueError("Use positive grid intervals or auto")
    reference = max((d for d in densities if d != "auto"), key=int, default="auto")
    limits = [np.full(args.dof, bound) for bound in (args.vlim, args.alim, args.jlim)]
    for seed in range(args.first_seed, args.first_seed + args.problems):
        rng = np.random.default_rng(seed)
        shape = (args.waypoints, args.dof)
        points = args.scale * (
            rng.uniform(-1, 1, shape) if args.distribution == "uniform" else rng.standard_normal(shape)
        )
        for method, jerk in (("TOPPRA3", True), ("TOPPRA", False)):
            rows = []
            for density in densities:
                rows.extend(
                    measure(
                        args,
                        density,
                        method,
                        seed,
                        partial(prepare, points, limits, density, jerk),
                        partial(check_limits, limits=limits if jerk else limits[:2], count=args.samples),
                    )
                )
            refs = [r["duration_s"] for r in rows if r["case"] == reference and "duration_s" in r]
            for row in rows:
                if refs and "duration_s" in row:
                    row["duration_ratio"] = row["duration_s"] / np.median(refs)
                yield row
