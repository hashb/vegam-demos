"""Hole drilling: a UR5 with a drill spindle drills 24 holes in a curved panel.
Each hole: hover, approach, plunge 36 mm/s along the drill axis against 185 N
of thrust, retract. The thrust and the spindle's reaction moment load the
joints on top of the robot's own dynamics.

Three ways to time the same holes:

- blended: one blended path through every hole. Along the drill axis the
  speed limit is the plunge feed during the plunge, the retract speed on the
  way out and the air speed elsewhere; sideways it stays under 8 mm/s while
  the bit is in the panel (ToolVelocity with callbacks in the drill frame, one
  for z and one for x and y, each with a scale along the path). ProcessTorque,
  a new constraint written below, limits the joint torques with the drilling
  wrench added while the bit cuts.
- rest to rest: a stop-and-go program, one plan per move (approach, plunge,
  retract, travel), with the same kind of limits.
- no wrench: the blended path with fast joint limits only, unaware of the
  drilling: it plunges far too fast and overloads the joints.

    python examples/python/hole_drilling.py
"""

import numpy as np

import vegam
from common import JointTorque, RobotModel, load_data, piecewise_linear, sample
from vegam import constraint

VELOCITY = [3.15, 3.15, 3.15, 3.2, 3.2, 3.2]
TORQUE = np.array([150, 150, 150, 28, 28, 28])  # N m, rated
THRUST = np.array([0, 0, 185.0])  # N, drill frame (z into the panel)
REACTION = np.array([0, 0, 2.2])  # N m, spindle reaction about the drill axis
PLUNGE_FEED = 0.036  # m/s
LATERAL_SPEED = 0.008  # m/s, sideways while drilling
AIR_SPEED, RETRACT_SPEED = 0.85, 0.18  # m/s
DRILL_ACCELERATION = 6.0  # m/s^2
TICK = 0.004  # s, controller period


class ProcessTorque(JointTorque):
    """|tau(q, qd, qdd) + e(s) J^T w| <= limit: the joint torques of the robot's
    dynamics plus those that hold the drilling wrench w (constant in the drill
    frame), scaled by the engagement e(s) from 0 to 1 along the path. The wrench
    term depends on the pose only: it adds to the constant part c of the rows."""

    def __init__(self, model, limit, force, moment, engagement):
        super().__init__(model, limit)
        self.force, self.moment, self.engagement = force, moment, engagement

    @property
    def is_position_dependent(self):
        return True

    def wrench_torques(self, s, q):
        return np.array(
            [self.engagement(si) * self.model.wrench_torque(qi, self.force, self.moment) for si, qi in zip(s, q)]
        )

    def compute_inequalities(self, path, gridpoints):
        a, b, c, F, g = super().compute_inequalities(path, gridpoints)
        return a, b, c + self.wrench_torques(gridpoints, path(gridpoints)), F, g

    def compute_limit_ratios(self, s, q, qd, qdd, qddd):
        tau = self.model.inverse_dynamics(q, qd, qdd) + self.wrench_torques(np.atleast_1d(s), q)
        return np.abs(tau) / self.limit


class Schedule:
    """Knots of a piecewise-linear scale, kept increasing: a knot at or before the
    last one replaces its value."""

    def __init__(self):
        self.s, self.v = [], []

    def push(self, s, v):
        if self.s and s < self.s[-1]:
            s = self.s[-1]
        if self.s and abs(s - self.s[-1]) < 1e-7:
            self.v[-1] = v
        else:
            self.s.append(s)
            self.v.append(v)

    def fn(self):
        return piecewise_linear(self.s, self.v)


data = load_data("hole_drilling")
drill = RobotModel(data["robot"])  # base to the drill tip, z into the panel
waypoints = np.array(data["waypoints"])
holes = data["holes"]  # waypoint indices: hover, entry, bottom, retract


def drilling_limits(z_scale=None, lateral_scale=None, engagement=None):
    """Feed along the drill axis (z), sideways speed (x, y) and joint torques with the drilling wrench."""
    return [
        constraint.ToolVelocity(drill.frame_velocity, [PLUNGE_FEED], axes=[2], scale=z_scale),
        constraint.ToolVelocity(drill.frame_velocity, [LATERAL_SPEED] * 2, axes=[0, 1], scale=lateral_scale),
        ProcessTorque(drill, TORQUE, THRUST, REACTION, engagement or (lambda s: 1.0)),
    ]


def measure(trajectory, engagement):
    """Peak torque ratio (dynamics plus the drilling wrench while engaged) and the
    fastest feed along the drill axis while the bit is in the panel."""
    smp = sample(trajectory, 2 * TICK)
    e = np.array([engagement(s) for s in smp.s]) if engagement else np.zeros(len(smp.s))
    wrench = np.array([ei * drill.wrench_torque(q, THRUST, REACTION) for ei, q in zip(e, smp.q)])
    torque = np.max(np.abs(drill.inverse_dynamics(smp.q, smp.qd, smp.qdd) + wrench) / TORQUE)
    feed = [drill.frame_velocity(q, qd)[2] for q, qd in zip(smp.q[e > 0.5], smp.qd[e > 0.5])]
    return np.array([trajectory.duration, torque, max(feed, default=0.0)])


# Blended: the scales along the path, from the waypoints of each hole.
path = vegam.BlendedPath(waypoints, 0.036)
knots = path.waypoint_positions
start, end = path.path_interval
air, retract, lateral_air = AIR_SPEED / PLUNGE_FEED, RETRACT_SPEED / PLUNGE_FEED, AIR_SPEED / LATERAL_SPEED
z, lateral, engagement = Schedule(), Schedule(), Schedule()  # drill axis speed, sideways speed, wrench (0 to 1)
z.push(start, air), lateral.push(start, lateral_air), engagement.push(start, 0)
for hover, entry, bottom, out in (knots[h] for h in holes):
    for s, v in (
        (hover + 0.45 * (entry - hover), air),
        (entry, 1),
        (bottom, 1),
        (bottom + 0.12 * (out - bottom), retract),
        (out, air),
    ):
        z.push(s, v)
    for s, v in (
        (hover + 0.55 * (entry - hover), lateral_air),
        (entry, 1),
        (bottom + 0.15 * (out - bottom), 1),
        (out, lateral_air),
    ):
        lateral.push(s, v)
    for s, v in ((entry, 0), (entry + 0.12 * (bottom - entry), 1), (bottom, 1), (bottom + 0.10 * (out - bottom), 0)):
        engagement.push(s, v)
z.push(end, air), lateral.push(end, lateral_air), engagement.push(end, 0)

limits = drilling_limits(z.fn(), lateral.fn(), engagement.fn()) + [
    constraint.JointVelocity(VELOCITY),
    constraint.JointAcceleration([12, 12, 16, 22, 22, 22]),
    constraint.ToolAccelerationNorm(drill.tool_acceleration, DRILL_ACCELERATION),
]
blended = measure(
    vegam.plan(path, limits, algorithm="toppra", cycle_time=TICK, raise_errors=True).trajectory, engagement.fn()
)

# Rest to rest: travel to the hover pose, approach, plunge, retract.
stops = np.zeros(3)
for k, (hover, entry, bottom, out) in enumerate(holes):
    moves = [("air", [holes[k - 1][3], hover])] if k else []
    moves += [("air", [hover, entry]), ("plunge", list(range(entry, bottom + 1))), ("retract", [bottom, out])]
    for kind, indices in moves:
        part = vegam.BlendedPath(waypoints[indices], 0.015)
        s0, s1 = part.path_interval
        cutting = None
        if kind == "plunge":
            cutting = piecewise_linear([s0, s0 + 0.12 * (s1 - s0), s1], [0, 1, 1])
            move_limits = drilling_limits(engagement=cutting)
        else:
            speed = RETRACT_SPEED if kind == "retract" else AIR_SPEED
            move_limits = [constraint.ToolVelocity(drill.frame_velocity, [speed] * 3), JointTorque(drill, TORQUE)]
        move_limits += [
            constraint.JointVelocity(VELOCITY),
            constraint.JointAcceleration([10, 10, 12, 18, 18, 18]),
            constraint.ToolAccelerationNorm(drill.tool_acceleration, DRILL_ACCELERATION),
        ]
        r = measure(
            vegam.plan(part, move_limits, algorithm="toppra", cycle_time=TICK, raise_errors=True).trajectory, cutting
        )
        stops = np.array([stops[0] + r[0], max(stops[1], r[1]), max(stops[2], r[2])])

# No wrench: fast joint limits only.
joints_only = [constraint.JointVelocity(VELOCITY), constraint.JointAcceleration([22, 22, 28, 40, 40, 40])]
fast = measure(
    vegam.plan(path, joints_only, algorithm="toppra", cycle_time=TICK, raise_errors=True).trajectory, engagement.fn()
)

print(f"{'':13s} {'time [s]':>9s} {'per hole [s]':>14s} {'peak torque':>12s} {'fastest plunge [mm/s]':>21s}")
for name, (duration, torque, feed) in (("blended", blended), ("rest to rest", stops), ("no wrench", fast)):
    print(f"{name:13s} {duration:9.3f} {duration / len(holes):14.3f} {torque:12.2f} {1000 * feed:21.1f}")
