"""Robot milling: a UR5 with a spindle mills six passes across a block. A robot
arm is compliant: the cutting force, which grows with the feed rate, pushes
the cutter off the programmed path by the joint compliance seen at the cutter,
C = J K^-1 J^T. The deflection must stay within 0.135 mm.

Three ways to time the same blended path (TOPPRA, second order):

- fixed fast: the full feed rate, 88 mm/s, on every pass.
- fixed safe: one feed rate, low enough for the softest pose of the whole
  program.
- adaptive: the full feed rate, and ToolDeflection, a new constraint written
  below, slows the cut only where the arm is soft.

The feed rate is a limit on the spindle's speed along its own x axis (the feed
direction), with vegam's ToolVelocity and a callback in the tool frame.

Unlike the C++ version, the torque limit here covers the robot's dynamics
only: the torque that resists the cutting force is proportional to the path
speed s', and vegam's Python API has no hook for such a term (the C++
JointTorque does). The table shows the peak torque with the cutting force
included: at the full feed it goes over the rating.

    python examples/python/robot_milling.py
"""

import numpy as np

import vegam
from common import JointTorque, RobotModel, load_data, piecewise_linear, sample
from vegam import constraint

VELOCITY = [3.15, 3.15, 3.15, 3.2, 3.2, 3.2]
ACCELERATION = [8, 8, 10, 15, 15, 15]
TORQUE = np.array([150, 150, 150, 28, 28, 28])  # N m, rated
STIFFNESS = np.array([4e5, 4e5, 4e5, 7.3e4, 7.3e4, 7.3e4])  # N m/rad
CUTTING_COEFFICIENT = 1350.0  # N per m/s of feed
TOLERANCE = 0.135e-3  # m, cutter deflection
MAX_FEED = 0.088  # m/s
AIR_SPEED = 0.55  # m/s, spindle speed off the cut
CYCLE = 0.008  # s, controller period


class Cutter:
    """The cutting force opposes the feed, f = -k_c e v (engagement e from 0 to 1),
    and deflects the cutter by C f with the compliance C = J K^-1 J^T."""

    def __init__(self, model, stiffness, coefficient):
        self.model, self.compliance_joint, self.coefficient = model, 1 / np.asarray(stiffness), coefficient

    def displacement(self, q, qd, engagement):
        J = self.model.frames(q)[1].T  # 3 x dof: tool point velocity per joint velocity
        return (J * self.compliance_joint) @ J.T @ (-self.coefficient * engagement * (J @ qd))

    def process_torque(self, q, qd, engagement):
        J = self.model.frames(q)[1].T
        return J.T @ (self.coefficient * engagement * (J @ qd))


class ToolDeflection(constraint.LinearConstraint):
    """|C f| <= tolerance. The deflection is linear in the joint velocity, so along
    the path it is d(s) s': an upper bound on the path speed (an xbound on x = s'^2)."""

    def __init__(self, cutter, tolerance, engagement):
        super().__init__()
        self.cutter, self.tolerance, self.engagement = cutter, tolerance, engagement

    def compute_xbound(self, path, gridpoints):
        q, qs, e = path(gridpoints), path(gridpoints, 1), [self.engagement(s) for s in gridpoints]
        d = np.array([np.linalg.norm(self.cutter.displacement(*x)) for x in zip(q, qs, e)])  # per unit of s'
        with np.errstate(divide="ignore"):
            return np.column_stack([np.zeros(len(d)), (self.tolerance / d) ** 2])

    def compute_limit_ratios(self, s, q, qd, qdd, qddd):
        e = [self.engagement(si) for si in np.atleast_1d(s)]
        return np.array([[np.linalg.norm(self.cutter.displacement(*x)) / self.tolerance] for x in zip(q, qd, e)])


data = load_data("robot_milling")
spindle = RobotModel(data["robot"])  # base to the cutter tip, x along the feed
cutter = Cutter(spindle, STIFFNESS, CUTTING_COEFFICIENT)
path = vegam.BlendedPath(data["waypoints"], data["blend"])
knots = path.waypoint_positions
start, end = path.path_interval

# Each pass: the cutter ramps into the material, cuts, and ramps out (waypoint
# indices: ramp start, cut start, cut end, ramp end).
passes = [[knots[i] for i in p] for p in data["passes"]]
engagement = piecewise_linear([s for p in passes for s in p], [0, 1, 1, 0] * len(passes))
feed_zone = [
    s
    for ramp_in, _, _, ramp_out in passes
    for s in (max(start, ramp_in - 0.025), ramp_in, ramp_out, min(end, ramp_out + 0.025))
]

# Fixed safe feed: the worst deflection per unit of feed over the cuts, at
# points about 0.004 apart along the path.
count = int(np.ceil((end - start) / 0.004))
worst = 0.0
for s in start + (end - start) * np.arange(count + 1) / count:
    if engagement(s) <= 0:
        continue
    q, qs = path(s), path(s, 1)  # q'(s): joint motion per unit of s'
    feed = abs(spindle.frame_velocity(q, qs)[0])
    if feed > 1e-9:
        worst = max(worst, np.linalg.norm(cutter.displacement(q, qs, engagement(s))) / feed)
safe_feed = min(MAX_FEED, 0.995 * TOLERANCE / worst)

print(f"Fixed safe feed: {1000 * safe_feed:.1f} mm/s\n")
print(f"{'':11s} {'time [s]':>9s} {'cutting time [s]':>16s} {'max deflection [mm]':>19s} {'peak torque':>12s}")
for mode in ("fixed fast", "fixed safe", "adaptive"):
    feed = safe_feed if mode == "fixed safe" else MAX_FEED
    feed_scale = piecewise_linear(feed_zone, [AIR_SPEED / feed, 1, 1, AIR_SPEED / feed] * len(passes))
    limits = [
        constraint.JointVelocity(VELOCITY),
        constraint.JointAcceleration(ACCELERATION),
        constraint.ToolVelocityNorm(spindle.tool_velocity, AIR_SPEED),
        constraint.ToolAccelerationNorm(spindle.tool_acceleration, 2.5),
        constraint.ToolVelocity(spindle.frame_velocity, [feed], axes=[0], scale=feed_scale),
        JointTorque(spindle, TORQUE),  # vegam's JointTorque, all points in one call (common.py)
    ]
    if mode == "adaptive":
        limits.append(ToolDeflection(cutter, TOLERANCE, engagement))
    trajectory = vegam.plan(path, limits, algorithm="toppra", cycle_time=CYCLE, raise_errors=True).trajectory

    cutting = sum(trajectory.time_at_path_position(b) - trajectory.time_at_path_position(a) for _, a, b, _ in passes)
    s = sample(trajectory, CYCLE)
    e = np.array([engagement(x) for x in s.s])
    deflection = max(np.linalg.norm(cutter.displacement(*x)) for x in zip(s.q, s.qd, e))
    tau = spindle.inverse_dynamics(s.q, s.qd, s.qdd) + np.array([cutter.process_torque(*x) for x in zip(s.q, s.qd, e)])
    print(
        f"{mode:11s} {trajectory.duration:9.3f} {cutting:16.3f} {1000 * deflection:19.4f} "
        f"{np.max(np.abs(tau) / TORQUE):12.2f}"
    )
