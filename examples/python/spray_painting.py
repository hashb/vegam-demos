"""Spray painting: a UR5 sprays a car door in six horizontal passes, 70 mm
apart. The paint film is even only if the gun crosses the door at a steady
speed, 240 mm/s here.

Two ways to time the same raster (a cubic spline through the joint samples, at
path positions in metres of gun travel):

- controlled: the gun speed along the passes (the nozzle frame's x axis)
  capped at 240 mm/s with vegam's ToolVelocity and a callback in the nozzle
  frame, and the gun's jerk limited (ToolJerkNorm). Joint limits still apply.
  The gun runs at 1 m/s at most off the door.
- joint: joint limits only, the joint speeds scaled down over the door so that
  a pass takes as long as at 240 mm/s on average. The gun speed then follows
  the arm's geometry.

    python examples/python/spray_painting.py
"""

import numpy as np

import vegam
from common import RobotModel, load_data, piecewise_linear, sample
from vegam import constraint

VELOCITY = np.array([3.15, 3.15, 3.15, 3.2, 3.2, 3.2])
ACCELERATION = [8, 8, 10, 15, 15, 15]
JERK = [80, 80, 100, 150, 150, 150]
SPEED = 0.24  # m/s, gun speed across the door
GUN_JERK = 32.0  # m/s^3
DOOR_WIDTH = 0.6  # m

data = load_data("spray_painting")
nozzle = RobotModel(data["robot"])  # base to the nozzle: z to the door, x along the passes
waypoints = np.array(data["waypoints"])
positions = np.array(data["positions"])  # m of gun travel
passes = data["passes"]  # first and last waypoint across the door

# joint: the factor on the joint speeds for which the passes take as long as at
# the gun speed, if the slowest joint sets the pace.
step_time = np.max(np.abs(np.diff(waypoints, axis=0)) / VELOCITY, axis=1)  # waypoint i to i + 1
unit_time = sum(step_time[first:last].sum() for first, last in passes)
joint_scale = unit_time * SPEED / (DOOR_WIDTH * len(passes))

# A gridpoint at every waypoint and halfway between.
grid = np.sort(np.concatenate([positions, (positions[1:] + positions[:-1]) / 2]))

path = vegam.SplineInterpolator(waypoints, positions, "not-a-knot")
print(f"{'':11s} {'time [s]':>9s} {'gun speed [mm/s]':>22s} {'within 5% of speed':>20s} {'gun jerk [m/s3]':>16s}")
for controlled in (True, False):
    # The limit at `cap` over the door (ramped in over 2 cm, 5 cm before it) and at 1 elsewhere.
    cap = SPEED if controlled else joint_scale
    s = [
        x
        for first, last in passes
        for x in (positions[first] - 0.07, positions[first] - 0.05, positions[last] + 0.05, positions[last] + 0.07)
    ]
    door = piecewise_linear(s, [1, cap, cap, 1] * len(passes))
    limits = [constraint.JointAcceleration(ACCELERATION), constraint.JointJerk(JERK)]
    if controlled:
        limits.append(constraint.JointVelocity(VELOCITY))
        limits.append(constraint.ToolVelocity(nozzle.frame_velocity, [1.0], axes=[0], scale=door))
        limits.append(constraint.ToolJerkNorm(nozzle.tool_jerk, GUN_JERK))
    else:
        limits.append(constraint.JointVelocity(VELOCITY, scale=door))
    result = vegam.plan(path, limits, algorithm="toppra3", gridpoints=grid, cycle_time=0.004, raise_errors=True)

    # Gun speed over the door and jerk everywhere, on 4 ms samples.
    smp = sample(result.trajectory, 0.004)
    jerk = max(np.linalg.norm(nozzle.tool_jerk(*x)) for x in zip(smp.q, smp.qd, smp.qdd, smp.qddd))
    over = np.zeros(len(smp.s), bool)
    for first, last in passes:
        over |= (smp.s >= positions[first]) & (smp.s <= positions[last])
    feed = np.array([abs(nozzle.frame_velocity(q, qd)[0]) for q, qd in zip(smp.q[over], smp.qd[over])])
    steady = np.mean(np.abs(feed / SPEED - 1) <= 0.05)
    print(
        f"{'controlled' if controlled else 'joint':11s} {result.trajectory.duration:9.3f} "
        f"{1000 * feed.min():14.1f}..{1000 * feed.max():.1f} {100 * steady:19.1f}% {jerk:16.1f}"
    )
