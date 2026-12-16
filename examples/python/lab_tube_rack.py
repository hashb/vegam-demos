"""Lab transport, tube rack: carry a rack of open tubes on a tray to an
analyzer without the rack sliding or the liquid sloshing out.

A loose object stays on the tray while the tray's acceleration minus gravity,
in the tray's own axes, stays inside the friction cone |f_xy| <= mu f_z.
TrayFriction below is a new constraint written in Python; a ToolJerkNorm
limit keeps the acceleration from changing abruptly. On the empty return
both are relaxed with a scale along the path.

    python examples/python/lab_tube_rack.py
"""

import numpy as np

import vegam
from common import RobotModel, load_data, sample
from vegam import constraint


class TrayFriction(constraint.LinearConstraint):
    """|f_xy| <= mu f_z for the specific force f = R^T (a - g) of the tray.

    Second order: along the path, f = A(s) sdd + B(s) sd^2 + C(s), so the cone
    becomes linear rows F (a u + b x + c) <= g in u = sdd and x = sd^2. The
    circle is approximated by an inscribed octagon. A scale above one adds
    slack, in multiples of the level tray's static friction.
    """

    SIDES = 8

    def __init__(self, tray, mu, scale=None):
        super().__init__()
        self.tray, self.mu, self.scale = tray, mu, scale
        inner = mu * np.cos(np.pi / self.SIDES)
        angles = 2 * np.pi * np.arange(self.SIDES) / self.SIDES
        self.rows = np.column_stack([np.cos(angles), np.sin(angles), -inner * np.ones(self.SIDES)])
        self.reference = inner * 9.81

    @property
    def is_position_dependent(self):
        return self.scale is not None

    @property
    def has_static_part(self):
        return True  # gravity

    def allowance(self, s):
        return self.reference * ((self.scale(s) if self.scale else 1.0) - 1)

    def compute_inequalities(self, path, gridpoints):
        q, qs, qss = path(gridpoints), path(gridpoints, 1), path(gridpoints, 2)
        zero = np.zeros_like(q)
        force = lambda q, qd, qdd: self.tray.tool_motion(q, qd, qdd)[2]  # noqa: E731
        # f is affine in qdd and quadratic in qd: separate the three terms.
        c = force(q, zero, zero)
        a = force(q, zero, qs) - c
        b = force(q, qs, qss) - c
        g = np.array([np.full(self.SIDES, self.allowance(s)) for s in gridpoints])
        F = np.broadcast_to(self.rows, (len(gridpoints), *self.rows.shape))
        return a, b, c, F, g

    def compute_limit_ratios(self, s, q, qd, qdd, qddd):
        # 1 at the edge of the cone, for vegam's check of the final trajectory.
        slack = np.array([self.allowance(si) for si in np.atleast_1d(s)])[:, None]
        f = self.tray.tool_motion(q, qd, qdd)[2]
        return np.maximum(0, 1 + (f @ self.rows.T - slack) / np.maximum(self.reference + slack, 1e-9))


data = load_data("lab_tube_rack")
tcp = RobotModel(data["robot"])  # base to the gripper TCP
tray = RobotModel(data["tray"])  # base to the tray centre, z up

FRICTION = 0.19  # rack on the tray
TOOL_JERK = 9.0  # m/s^3
EMPTY_SCALE = 16.0  # relax both limits on the empty return
velocity = [3.15, 3.15, 3.15, 3.2, 3.2, 3.2]
acceleration = [8, 8, 10, 15, 15, 15]
jerk = [80, 80, 100, 150, 150, 150]
TICK = 0.004

print(f"{'':12s} {'move':7s} {'time [s]':>9s} {'friction used':>15s} {'tool jerk [m/s3]':>16s}")
for protect in (False, True):
    for move in ("carry", "return"):
        path = vegam.BlendedPath(data["moves"][move]["waypoints"], 0.075)
        limits = [
            constraint.JointVelocity(velocity),
            constraint.JointAcceleration(acceleration),
            constraint.JointJerk(jerk),
        ]
        if protect:
            # The scale multiplies the limit at each path position: 1 while
            # carrying, 16 on the way back. Any function of the position works.
            factor = 1.0 if move == "carry" else EMPTY_SCALE
            scale = lambda s, factor=factor: factor  # noqa: E731
            limits.append(constraint.ToolJerkNorm(tcp.tool_jerk, TOOL_JERK, scale=scale))
            limits.append(TrayFriction(tray, FRICTION, scale))
        result = vegam.plan(path, limits, cycle_time=TICK, raise_errors=True)

        # Friction used: tangential over the most friction can hold (1 = sliding).
        s = sample(result.trajectory, TICK)
        f = tray.tool_motion(s.q, s.qd, s.qdd)[2]
        used = np.max(np.linalg.norm(f[:, :2], axis=1) / np.maximum(FRICTION * f[:, 2], 1e-9))
        peak_jerk = max(np.linalg.norm(tcp.tool_jerk(*x)) for x in zip(s.q, s.qd, s.qdd, s.qddd))
        label = "tray limits" if protect else "joints only"
        print(f"{label:12s} {move:7s} {result.trajectory.duration:9.3f} {used:15.2f} {peak_jerk:16.1f}")
