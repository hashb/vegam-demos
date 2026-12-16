"""Robot drawing: a UR5 draws an origami cat with a pen on a tilted board. The
line looks even when the pen moves at a steady speed on the paper, 180 mm/s
here.

Three ways to time the same drawing:

- blended: one blended path through every waypoint, strokes and pen lifts.
  The pen speed limit is 180 mm/s on the strokes and 0.75 m/s in the air
  (ToolVelocityNorm with a scale along the path), with limits on the pen's
  acceleration and jerk, so the pen sweeps through corners and between strokes
  without stopping.
- rest to rest: a stop-and-go program, one plan per move (lower the pen, draw
  a stroke, lift, travel) with the same limits.
- joints only: the blended path with joint limits alone.

    python examples/python/robot_drawing.py
"""

import numpy as np

import vegam
from common import RobotModel, load_data, piecewise_linear, sample
from vegam import constraint

VELOCITY = [3.15, 3.15, 3.15, 3.2, 3.2, 3.2]
ACCELERATION = [10, 10, 12, 18, 18, 18]
JERK = [120, 120, 150, 220, 220, 220]
DRAW_SPEED = 0.18  # m/s, pen on the paper
AIR_SPEED = 0.75  # m/s, pen lifted
PEN_ACCELERATION = 4.5  # m/s^2
PEN_JERK = 55.0  # m/s^3
BLEND = 0.04  # rad, corner tolerance of the blended path
TICK = 0.008  # s, controller period

data = load_data("robot_drawing")
pen = RobotModel(data["robot"])  # base to the pen tip


def limits_of(speed, speed_scale=None, tool=True):
    limits = [
        constraint.JointVelocity(VELOCITY),
        constraint.JointAcceleration(ACCELERATION),
        constraint.JointJerk(JERK),
    ]
    if tool:
        limits += [
            constraint.ToolVelocityNorm(pen.tool_velocity, speed, scale=speed_scale),
            constraint.ToolAccelerationNorm(pen.tool_acceleration, PEN_ACCELERATION),
            constraint.ToolJerkNorm(pen.tool_jerk, PEN_JERK),
        ]
    return limits


def summary(name, duration, q, qd, qdd, qddd, pen_down):
    """Over the drawn length: the share at 180 mm/s +- 15 %, and the peak pen jerk."""
    states = [pen.tool_state(*x) for x in zip(q, qd, qdd, qddd)]
    p = np.array([s[0] for s in states])
    speed = np.array([np.linalg.norm(s[1]) for s in states])
    jerk = max(np.linalg.norm(s[3]) for s in states)
    length = np.linalg.norm(np.diff(p, axis=0), axis=1) * pen_down[:-1]  # sample i - 1 to i
    steady = np.sum(length[np.abs(speed[1:] - DRAW_SPEED) <= 0.15 * DRAW_SPEED])
    print(f"{name:13s} {duration:9.3f} {100 * steady / np.sum(length):25.1f}% {jerk:16.1f}")


# Blended: the pen speed limit is 180 mm/s from each pen-down waypoint to the
# pen-up one, and rises to 0.75 m/s between strokes (the ramps start 55 % of the
# way from the previous waypoint and end 45 % of the way to the next).
path = vegam.BlendedPath(data["waypoints"], BLEND)
knots = path.waypoint_positions
start, end = path.path_interval
ratio = AIR_SPEED / DRAW_SPEED
s, v = [start], [ratio]
for down, up in data["strokes"]:
    s += [knots[down - 1] + 0.55 * (knots[down] - knots[down - 1]), knots[down], knots[up]]
    s += [knots[up] + 0.45 * (knots[up + 1] - knots[up])]
    v += [ratio, 1, 1, ratio]
speed_scale = piecewise_linear(s + [end], v + [ratio])


def blended(tool):
    trajectory = vegam.plan(
        path, limits_of(DRAW_SPEED, speed_scale, tool), cycle_time=TICK, raise_errors=True
    ).trajectory
    smp = sample(trajectory, TICK)
    pen_down = np.zeros(len(smp.s), bool)
    for down, up in data["strokes"]:
        pen_down |= (smp.s >= knots[down]) & (smp.s <= knots[up])
    return trajectory.duration, smp.q, smp.qd, smp.qdd, smp.qddd, pen_down


# Rest to rest: one plan per move, end to end.
duration, parts = 0.0, []
for move in data["rest_to_rest"]:
    part = vegam.BlendedPath(move["waypoints"], min(BLEND, 0.025))
    speed = DRAW_SPEED if move["pen_down"] else AIR_SPEED
    trajectory = vegam.plan(part, limits_of(speed), cycle_time=TICK, raise_errors=True).trajectory
    smp = sample(trajectory, TICK)
    first = 1 if parts else 0  # the first sample repeats the last one of the previous move
    parts.append(
        (smp.q[first:], smp.qd[first:], smp.qdd[first:], smp.qddd[first:], [move["pen_down"]] * (len(smp.q) - first))
    )
    duration += trajectory.duration
stops = [np.concatenate(x) for x in zip(*parts)]

print(f"{'':13s} {'time [s]':>9s} {'drawn at 180 mm/s +- 15%':>26s} {'pen jerk [m/s3]':>16s}")
summary("blended", *blended(True))
summary("rest to rest", duration, *stops)
summary("joints only", *blended(False))
