"""Machine tending: a UR5 loads blanks into a CNC machine and unloads the
finished parts, in six moves per cycle. Each move is a blended path timed with
joint limits, joint torque limits (with the 2.5 kg blank in the gripper when it
carries one), and TCP speed and acceleration limits that drop to a crawl inside
the machine's doorway.

One move runs while the CNC machines the part: the robot only has to be back
at the door when the shutter opens again, 4.8 s later. vegam's ``duration``
option stretches that move to exactly 4.8 s instead of rushing it and waiting:
same cycle time, a gentler move.

    python examples/python/machine_tending.py
"""

import numpy as np

import vegam
from common import JointTorque, RobotModel, load_data, piecewise_linear, sample
from vegam import constraint

VELOCITY = [3.15, 3.15, 3.15, 3.2, 3.2, 3.2]
ACCELERATION = [8, 8, 10, 15, 15, 15]
JERK = [80, 80, 100, 150, 150, 150]
TORQUE = np.array([150, 150, 150, 28, 28, 28])  # N m, rated
FREE_SPEED, FREE_ACCELERATION = 1.35, 4.0  # TCP, m/s and m/s^2
SLOW_SPEED, SLOW_ACCELERATION = 0.22, 0.75  # TCP in the doorway
BLANK_MASS, BLANK_RADIUS, BLANK_HEIGHT = 2.5, 0.071, 0.045  # kg, m
MACHINE_CYCLE, DOOR_TIME = 4.0, 0.4  # s
GRIP_DWELL = 0.144  # s, to close or open the gripper
TICK = 0.004  # s, controller period


def doorway_scale(spans, start, end, slow, fast):
    """A limit at ``slow`` in the doorway spans (lo, hi) and at ``fast`` elsewhere,
    ramped over 0.06 of path either side: given as the slow value and a scale."""
    s, v = [], []
    for lo, hi in spans:
        if lo > start:
            s.append(max(start, lo - 0.06))
            v.append(fast / slow)
        s += [lo, hi]
        v += [1, 1]
        if hi < end:
            s.append(min(end, hi + 0.06))
            v.append(fast / slow)
    return piecewise_linear(s, v)


def peaks(trajectory, model):
    """Largest torque ratio and TCP acceleration on the controller ticks."""
    s = sample(trajectory, TICK)
    torque = np.max(np.abs(model.inverse_dynamics(s.q, s.qd, s.qdd)) / TORQUE)
    acceleration = max(np.linalg.norm(model.tool_acceleration(*x)) for x in zip(s.q, s.qd, s.qdd))
    return torque, acceleration


data = load_data("machine_tending")
pace_to = MACHINE_CYCLE + 2 * DOOR_TIME  # the shutter closes, the CNC runs, the shutter opens

cycle = idle = 0.0
print(f"{'move':17s} {'blank':>7s} {'time [s]':>9s} {'peak torque':>12s} {'peak TCP acc [m/s2]':>20s}")
for move in data["moves"]:
    model = RobotModel(data["robot"])  # UR5 and gripper, base to the TCP
    if move["loaded"]:  # a solid cylinder in the gripper
        transverse = BLANK_MASS * (3 * BLANK_RADIUS**2 + BLANK_HEIGHT**2) / 12
        axial = BLANK_MASS * BLANK_RADIUS**2 / 2
        model.set_payload(BLANK_MASS, [0, 0, BLANK_HEIGHT / 2], [transverse, transverse, axial])
    path = vegam.BlendedPath(move["waypoints"], data["blend"])
    start, end = path.path_interval
    spans = move["slow_spans"]
    limits = [
        constraint.JointVelocity(VELOCITY),
        constraint.JointAcceleration(ACCELERATION),
        constraint.JointJerk(JERK),
        JointTorque(model, TORQUE),  # vegam's JointTorque, all points in one call (common.py)
    ]
    if spans:
        speed = doorway_scale(spans, start, end, SLOW_SPEED, FREE_SPEED)
        acceleration = doorway_scale(spans, start, end, SLOW_ACCELERATION, FREE_ACCELERATION)
        limits.append(constraint.ToolVelocityNorm(model.tool_velocity, SLOW_SPEED, scale=speed))
        limits.append(constraint.ToolAccelerationNorm(model.tool_acceleration, SLOW_ACCELERATION, scale=acceleration))
    else:
        limits.append(constraint.ToolVelocityNorm(model.tool_velocity, FREE_SPEED))
        limits.append(constraint.ToolAccelerationNorm(model.tool_acceleration, FREE_ACCELERATION))

    fastest = vegam.plan(path, limits, cycle_time=TICK, raise_errors=True).trajectory  # whole controller ticks
    torque, acc = peaks(fastest, model)
    blank = "yes" if move["loaded"] else ""
    print(f"{move['name']:17s} {blank:>7s} {fastest.duration:9.3f} {torque:12.2f} {acc:20.2f}")
    cycle += fastest.duration
    if move["name"] in ("Load blank", "Enter CNC", "Unload part", "Return to infeed"):
        cycle += GRIP_DWELL

    if move["paced"]:
        # The same move, timed to take exactly as long as the machine.
        paced = vegam.plan(path, limits, cycle_time=TICK, duration=pace_to, raise_errors=True).trajectory
        torque, acc = peaks(paced, model)
        print(f"{'  paced to CNC':17s} {'':>7s} {paced.duration:9.3f} {torque:12.2f} {acc:20.2f}")
        idle = max(0.0, pace_to - fastest.duration)
        cycle += idle

print(f"\nCycle: {cycle:.3f} s. At full speed the robot waits {idle:.3f} s for the CNC; paced, it never stops.")
