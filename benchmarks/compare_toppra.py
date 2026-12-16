"""Compare vegam with the original toppra package (pip install toppra).

Reports, for random paths, the computation time and trajectory duration of
toppra's TOPPRA, vegam's TOPPRA and vegam's jerk-limited TOPPRA3, and the
largest velocity / acceleration / jerk ratios of the outputs (sampled densely).
"""

import argparse
import time

import numpy as np
import toppra
import toppra.algorithm
import toppra.constraint

import vegam
import vegam.algorithm
import vegam.constraint


def max_ratios(traj, lims, n=20001):
    ts = np.linspace(0, traj.duration, n)
    return [np.max(np.abs(values) / lim) for values, lim in zip(traj.eval_derivatives(ts)[1:], lims, strict=False)]


def timed(f, reps):
    t0 = time.perf_counter()
    for _ in range(reps):
        result = f()
    return (time.perf_counter() - t0) / reps * 1e3, result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--dof", type=int, default=6)
    parser.add_argument("--N", type=int, default=100)
    parser.add_argument("--paths", type=int, default=5)
    parser.add_argument("--reps", type=int, default=3)
    args = parser.parse_args()

    dof = args.dof
    vlim, alim, jlim = 2.0 * np.ones(dof), 5.0 * np.ones(dof), 30.0 * np.ones(dof)
    grid = np.linspace(0, 1, args.N + 1)
    print(f"dof={dof}, N={args.N}")
    print(
        f"{'path':>4} | {'toppra [ms]':>11} {'T [s]':>7} | {'vegam [ms]':>10} {'T [s]':>7} "
        f"| {'TOPPRA3 [ms]':>12} {'T [s]':>7} {'v/vmax':>7} {'a/amax':>7} {'j/jmax':>7}"
    )
    for seed in range(args.paths):
        rng = np.random.default_rng(seed)
        ss = np.linspace(0, 1, 6)
        way = rng.standard_normal((6, dof))

        ref_path = toppra.SplineInterpolator(ss, way, bc_type="clamped")
        ref = toppra.algorithm.TOPPRA(
            [
                toppra.constraint.JointVelocityConstraint(np.stack([-vlim, vlim], 1)),
                toppra.constraint.JointAccelerationConstraint(np.stack([-alim, alim], 1)),
            ],
            ref_path,
            gridpoints=grid,
            parametrizer="ParametrizeConstAccel",
        )
        t_ref, traj_ref = timed(ref.compute_trajectory, args.reps)

        path = vegam.SplineInterpolator(way, ss, bc_type="clamped")
        pcs = [vegam.constraint.JointVelocity(vlim), vegam.constraint.JointAcceleration(alim)]
        ours = vegam.algorithm.TOPPRA(path, pcs, gridpoints=grid)
        # Like toppra: one solve, the output is not checked between gridpoints.
        ours.set_limit_enforcement(max_iterations=0)
        t_ours, traj_ours = timed(ours.compute_trajectory, args.reps)

        jerk = vegam.algorithm.TOPPRA3(path, pcs + [vegam.constraint.JointJerk(jlim)], gridpoints=grid)
        t_jerk, traj_jerk = timed(jerk.compute_trajectory, args.reps)
        r = max_ratios(traj_jerk, (vlim, alim, jlim))
        print(
            f"{seed:>4} | {t_ref:>11.2f} {traj_ref.duration:>7.3f} | {t_ours:>10.2f} "
            f"{traj_ours.duration:>7.3f} | {t_jerk:>12.1f} {traj_jerk.duration:>7.3f} "
            f"{r[0]:>7.3f} {r[1]:>7.3f} {r[2]:>7.3f}"
        )


if __name__ == "__main__":
    main()
