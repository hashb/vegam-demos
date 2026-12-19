"""Retiming collision-checked MotionBenchMaker paths planned by VAMP."""

import json
from functools import partial
from pathlib import Path
from time import perf_counter_ns

import numpy as np

from study import measure

# Joint limits (Panda: Franka datasheet; UR5: UR datasheet for v/tau, a/j assumed).
ROBOTS = {
    "panda": dict(
        vlim=[2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61],
        alim=[15.0, 7.5, 10.0, 12.5, 15.0, 20.0, 20.0],
        jlim=[7500.0, 3750.0, 5000.0, 6250.0, 7500.0, 10000.0, 10000.0],
        tau_lim=[87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0],
        urdf="panda/panda.urdf",
    ),
    "ur5": dict(
        vlim=[np.pi] * 6,
        alim=[8.0] * 6,
        jlim=[200.0] * 6,
        tau_lim=[150.0, 150.0, 150.0, 28.0, 28.0, 28.0],
        urdf="ur5/ur5.urdf",
    ),
}

TOLERANCE = 1.01


def chord_spline(cls, waypoints, *, native=False):
    """Clamped cubic spline through the waypoints, parameterized on [0, 1] by
    the cumulative joint-space distance."""
    d = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(waypoints, axis=0), axis=1))]
    ss = d / d[-1]
    if native:
        return cls(waypoints, ss, bc_type="clamped"), ss
    return cls(ss, waypoints, bc_type="clamped"), ss


def densify(waypoints, k):
    """Insert k - 1 evenly spaced points on each polyline segment."""
    pts = [waypoints[0]]
    for a, b in zip(waypoints[:-1], waypoints[1:], strict=False):
        pts.extend(a + (b - a) * t for t in np.linspace(0, 1, k + 1)[1:])
    return np.array(pts)


def path_valid(vamp_module, env, q):
    """Checks every configuration and the straight motions between consecutive
    samples (VAMP subdivides each at its collision-checking resolution)."""
    q = q.astype(np.float32)
    return all(vamp_module.validate_motion(a, b, env, True) for a, b in zip(q[:-1], q[1:], strict=False))


def load_dynamics(urdf, joint_names):
    """Inverse dynamics of the arm joints (other joints, e.g. fingers, locked)."""
    import pinocchio as pin

    full = pin.buildModelFromUrdf(urdf)
    lock = [full.getJointId(n) for n in full.names[1:] if n not in joint_names]
    model = pin.buildReducedModel(full, lock, pin.neutral(full)) if lock else full
    assert list(model.names[1:]) == list(joint_names), model.names[1:]
    data = model.createData()
    return lambda q, qd, qdd: pin.rnea(model, data, q, qd, qdd)


def options(parser):
    parser.add_argument("--vamp-resources", type=Path, help="VAMP resources with converted problems.json")
    parser.add_argument("--robot", choices=sorted(ROBOTS), default="ur5")
    parser.add_argument("--scene", nargs="*", default=[], help="problem families (default: all seven)")
    parser.add_argument("--problems", type=int, default=20, help="problems per family (at most 100)")
    parser.add_argument(
        "--baselines",
        nargs="*",
        choices=["toppra"],
        default=["toppra"],
        help="Pass no value to skip Python TOPPRA",
    )
    parser.add_argument("--gridpoints-per-segment", type=int, default=20)
    parser.add_argument(
        "--max-densify", type=int, default=3, help="halvings of the polyline segments tried when a path collides"
    )
    parser.add_argument("--alim", type=float, nargs="*", help="override acceleration limits")
    parser.add_argument("--jlim", type=float, nargs="*", help="override jerk limits")
    parser.add_argument(
        "--speed-scale", type=float, default=1.0, help="scale of the velocity, acceleration and jerk limits"
    )
    parser.add_argument(
        "--torque", action="store_true", help="add joint torque limits (needs Pinocchio: pip install pin)"
    )
    parser.add_argument(
        "--deviation",
        type=float,
        default=0.0,
        help="also run TOPPRA3 on the path smoothed within this deviation [rad] and check that it is collision-free",
    )
    parser.add_argument("--samples", type=int, default=4001)


def prepare(method, points, limits, dynamics, args):
    import vegam
    from vegam import algorithm
    from vegam import constraint as vg

    v, a, j, tau = limits
    ref = method == "TOPPRA Python"
    if ref:
        import toppra

        tc = toppra.constraint
        path, ss = chord_spline(toppra.SplineInterpolator, points)
        pcs = [tc.JointVelocityConstraint(v), tc.JointAccelerationConstraint(a)]
        if dynamics:
            pcs.append(tc.JointTorqueConstraint(dynamics, np.stack([-tau, tau], 1), np.zeros(len(v))))
    else:
        path, ss = chord_spline(vegam.SplineInterpolator, points, native=True)
        pcs = [vg.JointVelocity(v), vg.JointAcceleration(a)]
        if dynamics:
            pcs.append(vg.JointTorque(dynamics, tau))
    grid = np.r_[np.linspace(ss[:-1], ss[1:], args.gridpoints_per_segment, endpoint=False, axis=1).ravel(), 1.0]
    if ref:
        return [
            toppra.algorithm.TOPPRA(
                pcs, path, gridpoints=grid, solver_wrapper="seidel", parametrizer="ParametrizeConstAccel"
            )
        ]
    if method == "TOPPRA":
        options = vegam.PlanOptions(gridpoints=grid, enforcement=vegam.LimitEnforcementOptions(max_iterations=0))
        return [algorithm.TOPPRA(path, pcs, options=options)]
    if method == "TOPPRA3 + deviation":
        path = vegam.smooth_path(path, args.deviation, grid)
    return [algorithm.TOPPRA3(path, pcs + [vg.JointJerk(j)], options=vegam.PlanOptions(gridpoints=grid))]


def check(module, env, limits, dynamics, count, method, solvers, trajectories):
    traj = trajectories[0]
    ts = np.linspace(0, traj.duration, count)
    q, v, a = (traj(ts, order) for order in range(3))
    # Constant acceleration can jump between intervals. Sample a finite difference
    # in that case, since segment-local derivatives miss those jumps.
    if method in ("TOPPRA", "TOPPRA Python"):
        jerk = np.gradient(a, ts, axis=0)
    else:
        jerk = traj(ts, 3)
    peaks = {
        k: np.max(np.abs(x) / lim)
        for k, x, lim in zip(("v_ratio", "a_ratio", "j_ratio"), (v, a, jerk), limits[:3], strict=True)
    }
    if dynamics:
        stride = max(1, len(ts) // 1000)
        forces = np.array([dynamics(*state) for state in zip(q[::stride], v[::stride], a[::stride], strict=True)])
        peaks["tau_ratio"] = np.max(np.abs(forces) / limits[3])
    clear = path_valid(module, env, q)
    common = clear and all(v <= TOLERANCE for k, v in peaks.items() if k != "j_ratio")
    return dict(
        **peaks,
        collision_free=int(clear),
        common_pass=int(common),
        success=int(common and peaks["j_ratio"] <= TOLERANCE),
    )


def run(args):
    import vamp

    import vegam

    with (args.vamp_resources / args.robot / "problems.json").open() as f:
        problems = json.load(f)
    module, planner, settings, simplify = vamp.configure_robot_and_planner_with_kwargs(args.robot, "rrtc")
    sampler = module.halton()
    spec = ROBOTS[args.robot]
    dynamics = load_dynamics(str(args.vamp_resources / spec["urdf"]), problems["joints"]) if args.torque else None
    v = args.speed_scale * np.array(spec["vlim"])
    limits = [
        v,
        args.speed_scale * np.array(args.alim or spec["alim"]) * np.ones_like(v),
        args.speed_scale * np.array(args.jlim or spec["jlim"]) * np.ones_like(v),
        np.array(spec["tau_lim"]),
    ]
    methods = ["TOPPRA3", "TOPPRA"]
    if args.baselines:
        methods.append("TOPPRA Python")
    if args.deviation > 0:
        methods.append("TOPPRA3 + deviation")

    for scene in args.scene or sorted(problems["problems"]):
        for index, data in enumerate(problems["problems"][scene][: args.problems]):
            if not data["valid"]:
                continue
            env = vamp.problem_dict_to_vamp(data)
            sampler.reset()
            start = perf_counter_ns()
            result = planner(data["start"], data["goals"], env, settings, sampler)
            if result.solved:
                polyline = module.simplify(result.path, env, simplify, sampler).path.numpy().astype(float)
                polyline = polyline[np.r_[True, np.linalg.norm(np.diff(polyline, axis=0), axis=1) > 1e-9]]
            plan_ms = (perf_counter_ns() - start) / 1e6
            failure = "planning"
            if result.solved and len(polyline) > 1:
                failure = "spline collision"
                for level in range(args.max_densify + 1):
                    points = densify(polyline, 2**level)
                    path, _ = chord_spline(vegam.SplineInterpolator, points, native=True)
                    if path_valid(module, env, path(np.linspace(0, 1, 2001))):
                        failure = None
                        break
            for method in methods:
                if failure:
                    for rep in range(args.reps):
                        yield dict(
                            case=scene,
                            method=method,
                            input=index,
                            rep=rep,
                            robot=args.robot,
                            success=0,
                            failure=failure,
                            plan_ms=plan_ms,
                        )
                    continue
                setup = partial(prepare, method, points, limits, dynamics, args)
                validate = partial(check, module, env, limits, dynamics, args.samples, method)
                for row in measure(args, scene, method, index, setup, validate):
                    yield dict(row, plan_ms=plan_ms, robot=args.robot)
