"""Arc welding: the first fillet seam of the welding demo. An air move from the
ready pose, a lead-in onto the seam, 0.3 m of seam with a 2 mm weave at
12 mm/s, and a lead-out. The weld needs a steady travel speed along the seam:
too slow and the bead grows, too fast and it thins.

Three ways to time the same path (a cubic spline through the joint samples, at
path positions that run in metres along the seam):

- frame: the speed along the seam only (the torch frame's x axis) capped at
  the travel speed, and the torch jerk on each axis, with vegam's ToolVelocity
  and ToolJerk and callbacks in the torch frame's axes. The weave on top does
  not slow the travel.
- norm: the same limits on the TCP speed (world norm), vegam's
  ToolVelocityNorm and ToolJerkNorm. The weave's side-to-side speed counts
  against the cap, so the travel dips at every weave stroke.
- joint: joint limits only, with the joint speeds scaled down on the seam so
  that it takes as long as at the travel speed.

    python examples/python/arc_welding.py
"""

import numpy as np

import vegam
from common import RobotModel, load_data, sample, zone_scale
from vegam import constraint

VELOCITY = np.array([3.4, 3.05, 3.14, 6.28, 6.28, 9.6])  # FANUC M-20iA
ACCELERATION = [7, 7, 8, 18, 18, 25]
JERK = [50, 50, 60, 150, 150, 220]
TRAVEL = 0.012  # m/s along the seam with the arc on
TORCH_JERK = 5.0  # m/s^3 on the seam
MARGIN = 0.003  # m of path: the speed cap starts before the arc and ends after it
OFF = 1e3  # the factor that switches a limit off

data = load_data("arc_welding")
tcp = RobotModel(data["robot"])  # base to the wire tip
torch = RobotModel(data["torch_frame"])  # the same point, x along the seam
waypoints = np.array(data["waypoints"])
positions = np.array(data["positions"])  # m along the seam; air: m of TCP and 0.1 m per rad
start, end = positions[0], positions[-1]
weld = next(z for z in data["zones"] if z["kind"] == "weld")
s0, s1 = weld["s0"], weld["s1"]

path = vegam.SplineInterpolator(waypoints, positions, "not-a-knot")

# Grid: the waypoints, and a few points either side of the arc start and stop,
# where the limits change.
edges = [e + sign * d for e in (s0, s1) for sign in (-1, 1) for d in (0.0005, 0.001, 0.002, 0.004)]
g = sorted([*positions, *edges])
grid = [start]
for x in g:
    if grid[-1] + 2e-4 < x < end - 2e-4:
        grid.append(x)
grid.append(end)

# joint: the factor on the joint speeds for which the seam takes as long as at
# the travel speed, if the slowest joint sets the pace.
on_seam = (positions[1:] > s0) & (positions[:-1] < s1)
unit_time = np.sum(np.max(np.abs(np.diff(waypoints, axis=0)) / VELOCITY, axis=1)[on_seam])
joint_scale = min(1.0, unit_time * TRAVEL / (s1 - s0))

speed_cap = zone_scale([(s0 - MARGIN, s1 + MARGIN, TRAVEL)], start, end, OFF)
seam = zone_scale([(s0, s1, 1)], start, end, OFF)

print(f"{'':6s} {'time [s]':>9s} {'seam time [s]':>13s} {'within 5% of travel':>22s} {'travel min..max [mm/s]':>24s}")
for mode in ("frame", "norm", "joint"):
    limits = [constraint.JointAcceleration(ACCELERATION), constraint.JointJerk(JERK)]
    if mode == "joint":
        limits.append(constraint.JointVelocity(VELOCITY, scale=zone_scale([(s0, s1, joint_scale)], start, end, 1)))
    else:
        limits.append(constraint.JointVelocity(VELOCITY))
    if mode == "frame":
        # The cap on x only (axes [0]); the jerk limit on each of x, y and z.
        limits.append(constraint.ToolVelocity(torch.frame_velocity, [1.0], axes=[0], scale=speed_cap))
        limits.append(constraint.ToolJerk(torch.frame_jerk, [TORCH_JERK] * 3, scale=seam))
    elif mode == "norm":
        limits.append(constraint.ToolVelocityNorm(tcp.tool_velocity, 1.0, scale=speed_cap))
        limits.append(constraint.ToolJerkNorm(tcp.tool_jerk, TORCH_JERK, scale=seam))
    result = vegam.plan(path, limits, algorithm="toppra3", gridpoints=grid, raise_errors=True)
    trajectory = result.trajectory

    # Travel speed (along the seam) on 10 ms samples, weighted by the length welded.
    s = sample(trajectory, 0.01)
    welding = (s.s >= s0) & (s.s <= s1)
    welding[0] = False
    speed = np.array([abs(torch.frame_velocity(q, qd)[0]) for q, qd in zip(s.q[welding], s.qd[welding])])
    length = speed * np.diff(s.t)[welding[1:]]
    good = np.sum(length[np.abs(speed / TRAVEL - 1) <= 0.05]) / np.sum(length)
    seam_time = trajectory.time_at_path_position(s1) - trajectory.time_at_path_position(s0)
    print(
        f"{mode:6s} {trajectory.duration:9.3f} {seam_time:13.3f} {100 * good:21.1f}% "
        f"{1000 * speed.min():14.2f}..{1000 * speed.max():.2f}"
    )
print("\nAt 12 mm/s the 0.3 m seam takes 25 s.")
