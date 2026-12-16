"""Palletizing: a UR5 with a four-cup vacuum gripper carries a 7 kg case from
a conveyor to a pallet, then returns empty. Three ways to time the same two
moves:

- torque + grip: joint torque limits from the robot's dynamics with the case
  on the gripper (vegam's JointTorque, see common.JointTorque), and
  the suction cups' pull and shear limits (SuctionGrip, a new constraint
  written below). Each case and placement gets the speed it can take.
- fixed: joint acceleration and jerk limits scaled down once, by the largest
  factor that keeps this case within the torque and grip limits. The usual
  way: every case moves at the speed of the worst one.
- untuned: the robot's fastest joint limits, unaware of the payload.

The straight moves up from the conveyor and down onto the pallet keep the cup
speed at 0.5 m/s.

    python examples/python/palletizing.py
"""

import numpy as np

import vegam
from common import JointTorque, RobotModel, load_data, sample, zone_scale
from vegam import constraint

# Joint limits of the cell: datasheet speeds, and the fastest accelerations
# and jerks of a well-tuned cell with a light tool.
VELOCITY = np.array([3.15, 3.15, 3.15, 3.2, 3.2, 3.2])
ACCELERATION = np.array([14, 14, 16, 24, 24, 24])
JERK = np.array([140, 140, 160, 240, 240, 240])
TORQUE = np.array([150, 150, 150, 28, 28, 28])  # N m, rated
MASS = 7.0  # kg, the case
CUPS = [(0.07, 0.045), (0.07, -0.045), (-0.07, 0.045), (-0.07, -0.045)]  # tool frame [m]
PULL, SHEAR = 45.0, 22.0  # N per cup
LINEAR_SPEED = 0.5  # m/s, straight up and down
DWELL = 0.35  # s, vacuum on and off


class SuctionGrip(constraint.LinearConstraint):
    """Pull and shear limits of the cups holding the robot model's payload.

    The gripper applies the wrench W that moves the payload against gravity
    (force m (a - g), and the moment of its angular acceleration and velocity).
    The cups share it as a rigid plate on equally stiff cups (the least-squares
    split): a moment about an in-plane axis peels the cups on one side. Along
    the path, W = A(s) sdd + B(s) sd^2 + C(s), so the limits are linear rows
    F (a u + b x + c) <= g in u = sdd and x = sd^2 with 6 variables (W).
    """

    def __init__(self, model, cups, pull, shear):
        super().__init__()
        self.model = model
        n = len(cups)
        # Cup forces (3 per cup, on the payload) to the wrench about the tool frame origin.
        A = np.zeros((6, 3 * n))
        for i, (x, y) in enumerate(cups):
            A[:3, 3 * i : 3 * i + 3] = np.eye(3)
            A[3:, 3 * i : 3 * i + 3] = [[0, 0, y], [0, 0, -x], [-y, x, 0]]  # r x f, r = (x, y, 0)
        split = np.linalg.pinv(A)  # wrench to cup forces
        # Rows: the pull of each cup (force toward the flange, -z), then the four
        # sides +-fx +-fy of each cup's shear diamond.
        pull_rows = [-split[3 * i + 2] for i in range(n)]
        shear_rows = [sx * split[3 * i] + sy * split[3 * i + 1] for i in range(n) for sx in (1, -1) for sy in (1, -1)]
        self.rows = np.array(pull_rows + shear_rows)
        self.limits = np.array([pull] * n + [shear] * 4 * n)
        self.n = n

    @property
    def is_position_dependent(self):
        return False

    @property
    def has_static_part(self):
        return True  # gravity

    def wrench(self, q, qd, qdd):
        """Force and moment of the gripper on the payload (tool frame), for n samples (n, 6)."""
        return np.hstack(self.model.payload.wrench(*self.model.tool_motion(q, qd, qdd)))

    def ratios(self, q, qd, qdd):
        """Pull of each cup, then |fx| + |fy| of each cup, over their limits (n samples)."""
        v = self.wrench(q, qd, qdd) @ self.rows.T
        n = self.n
        return np.hstack([np.maximum(v[:, :n], 0) / PULL, v[:, n:].reshape(-1, n, 4).max(axis=2) / SHEAR])

    def compute_inequalities(self, path, gridpoints):
        q, qs, qss = path(gridpoints), path(gridpoints, 1), path(gridpoints, 2)
        zero = np.zeros_like(q)
        # The wrench is affine in qdd and quadratic in qd: separate the three terms.
        c = self.wrench(q, zero, zero)
        a = self.wrench(q, zero, qs) - c
        b = self.wrench(q, qs, qss) - c
        return a, b, c, self.rows, self.limits

    def compute_limit_ratios(self, s, q, qd, qdd, qddd):
        return self.ratios(q, qd, qdd)


def load_move(move, chain, carrying):
    """The move's path, its straight sections, and a robot model with the case on
    the gripper or without it."""
    path = vegam.BlendedPath(move["waypoints"], 0.1)
    sw = path.waypoint_positions
    straight = [(sw[i], sw[i + 1], 1) for i, seg in enumerate(move["segments"]) if seg["linear"]]
    model = RobotModel(chain)  # UR5 and gripper, base to the cup faces
    if carrying:
        x, y, z = 0.24, 0.16, 0.14  # case size [m]; z points into the case
        inertia = MASS / 12 * np.array([y * y + z * z, x * x + z * z, x * x + y * y])
        model.set_payload(MASS, [0, 0, z / 2], inertia)
    return path, straight, model, carrying


def plan_move(move, mode, k=1.0, dt=0.004):
    """Plan one move; return its duration and peak torque and grip ratios on samples dt apart."""
    path, straight, model, carrying = move
    grip = SuctionGrip(model, CUPS, PULL, SHEAR)

    scale = k if mode == "fixed" else 1.0
    start, end = path.path_interval
    limits = [
        constraint.JointVelocity(VELOCITY),
        constraint.JointAcceleration(ACCELERATION * scale),
        constraint.JointJerk(JERK * scale),
        # Cup speed on the straight moves only (100 times the limit elsewhere).
        constraint.ToolVelocityNorm(model.tool_velocity, LINEAR_SPEED, scale=zone_scale(straight, start, end, 100)),
    ]
    if mode == "torque + grip":
        limits.append(JointTorque(model, TORQUE))  # vegam's JointTorque, all points in one call (common.py)
        if carrying:
            limits.append(grip)
    result = vegam.plan(path, limits, algorithm="toppra3", raise_errors=True)

    s = sample(result.trajectory, dt)
    torque = np.max(np.abs(model.inverse_dynamics(s.q, s.qd, s.qdd)) / TORQUE)
    grip_peak = np.max(grip.ratios(s.q, s.qd, s.qdd)) if carrying else 0.0
    return result.trajectory.duration, torque, grip_peak


data = load_data("palletizing")
carry = load_move(data["moves"]["carry"], data["robot"], carrying=True)
back = load_move(data["moves"]["return"], data["robot"], carrying=False)


# Fixed limits: the largest factor k on the joint acceleration and jerk limits
# for which both moves stay within the torque and grip limits.
def worst(k):
    _, torque, grip = plan_move(carry, "fixed", k, dt=0.01)
    _, torque_back, _ = plan_move(back, "fixed", k, dt=0.01)
    return max(torque, grip, torque_back)


lo, hi = 0.02, 1.0
if worst(hi) <= 1:
    lo = hi
for _ in range(9 if lo < hi else 0):
    mid = np.sqrt(lo * hi)
    lo, hi = (mid, hi) if worst(mid) <= 1 else (lo, mid)

print(f"Fixed limits: {lo:.2f} x the joint acceleration and jerk limits\n")
print(f"{'':15s} {'cycle [s]':>10s} {'carry [s]':>10s} {'return [s]':>11s} {'peak torque':>12s} {'peak grip':>10s}")
for mode in ("torque + grip", "fixed", "untuned"):
    t_carry, torque, grip = plan_move(carry, mode, lo)
    t_back, torque_back, _ = plan_move(back, mode, lo)
    cycle = t_carry + t_back + DWELL
    print(f"{mode:15s} {cycle:10.3f} {t_carry:10.3f} {t_back:11.3f} {max(torque, torque_back):12.2f} {grip:10.2f}")
print("\nRatios above 1 exceed a motor's rated torque or pull a cup off the case.")
