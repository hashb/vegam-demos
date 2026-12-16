"""Fly-by inspection: a UR5 with a camera tours eleven views of a circuit board
and takes an image at each without stopping. Motion blur is the distance a
point travels across the sensor during the exposure, so a budget of 1 px at
300 us is a pixel speed limit of 3333 px/s.

Three ways to time the same tour (a cubic spline through the joint samples):

- image: ImageVelocity, a new constraint (in common.py), bounds the pixel speed
  of board points across the image near each capture, whatever mix of camera
  motion and rotation causes it.
- tool: vegam's ToolVelocityNorm near each capture, at the camera speed that
  gives the blur budget for a flat target straight ahead. It ignores the
  camera's rotation and the depth of the scene.
- stop: stop and go, rest to rest between the views, with a wait for the
  vibration to settle at each capture.

All three keep the camera acceleration under 6 m/s^2 (ToolAccelerationNorm).

    python examples/python/inspection.py
"""

import numpy as np

import vegam
from common import ImageVelocity, PinholeCamera, RobotModel, load_data, zone_scale
from vegam import constraint

VELOCITY = [3.15, 3.15, 3.15, 3.2, 3.2, 3.2]
ACCELERATION = [12, 12, 14, 20, 20, 20]
JERK = [120, 120, 140, 200, 200, 200]
CAMERA_ACCELERATION = 6.0  # m/s^2
EXPOSURE = 300e-6  # s
BLUR = 1.0  # px, allowed motion blur
WINDOW = 0.015  # m of camera path before and after each capture
EDGE = 0.002  # m, the limits start this far before each window and end this far after it
SETTLE = 0.15  # s, stop and go: wait after stopping before the image
OFF = 1e3  # the factor that switches a limit off


def grid_of(positions, captures):
    """A gridpoint every third waypoint; with captures, 8 intervals across each
    capture window and one at the capture itself (the pixel speed limit is
    exact at gridpoints)."""
    end = positions[-1]
    g = list(positions[::3])
    for c in captures:
        a, b = max(0.0, c["s"] - WINDOW), min(end, c["s"] + WINDOW)
        g += [a + (b - a) * k / 8 for k in range(9)] + [a - EDGE, b + EDGE, a - 2 * EDGE, b + 2 * EDGE, c["s"]]
    at_capture = {c["s"] for c in captures}
    out = [0.0]
    for x in sorted(g):
        if x <= 0 or x >= end:
            continue
        if x > out[-1] + 1e-4:
            out.append(x)
        elif x in at_capture:
            out[-1] = x  # keep the capture, drop the point just before it
    return out + [end]


data = load_data("inspection")
robot = RobotModel(data["robot"])  # base to the camera: z along the optical axis
intrinsics = data["intrinsics"]
camera = PinholeCamera(robot, intrinsics["fx"], intrinsics["fy"], intrinsics["cx"], intrinsics["cy"])
waypoints = np.array(data["waypoints"])
positions = np.array(data["positions"])  # camera path, plus 0.1 m per rad of joint motion
end = positions[-1]
captures = data["captures"]
pixel_limit = BLUR / EXPOSURE  # px/s


def joint_and_camera():
    return [
        constraint.JointVelocity(VELOCITY),
        constraint.JointAcceleration(ACCELERATION),
        constraint.JointJerk(JERK),
        constraint.ToolAccelerationNorm(robot.tool_acceleration, CAMERA_ACCELERATION),
    ]


print(f"{'':6s} {'time [s]':>9s} {'worst blur [px]':>17s} {'camera speed at captures [m/s]':>30s}")
for mode in ("image", "tool"):
    limits = joint_and_camera()
    speed_caps = []
    for c in captures:
        a, b = max(0.0, c["s"] - WINDOW) - EDGE, min(end, c["s"] + WINDOW) + EDGE
        if mode == "image":
            limits.append(ImageVelocity(camera, c["points"], pixel_limit, zone_scale([(a, b, 1)], 0, end, OFF)))
        else:  # the camera speed at which a flat target at the standoff moves at the pixel speed
            speed_caps.append((a, b, pixel_limit * c["standoff"] / camera.fx))
    if mode == "tool":
        limits.append(constraint.ToolVelocityNorm(robot.tool_velocity, 1.0, scale=zone_scale(speed_caps, 0, end, OFF)))
    path = vegam.SplineInterpolator(waypoints, positions, "not-a-knot")
    result = vegam.plan(path, limits, algorithm="toppra3", gridpoints=grid_of(positions, captures), raise_errors=True)
    trajectory = result.trajectory

    # Blur and camera speed at the moment of each capture.
    times = [trajectory.time_at_path_position(c["s"]) for c in captures]
    q, qd = trajectory(times), trajectory(times, 1)
    blur = max(camera.pixel_speed(q[k], qd[k], np.array(c["points"]))[0] * EXPOSURE for k, c in enumerate(captures))
    speed = [np.linalg.norm(robot.tool_velocity(qk, qdk)) for qk, qdk in zip(q, qd)]
    print(f"{mode:6s} {trajectory.duration:9.3f} {blur:17.3f} {min(speed):22.3f}..{max(speed):.3f}")

# Stop and go: one rest-to-rest plan between each pair of views.
views = [0, *(int(np.flatnonzero(positions == c["s"])[0]) for c in captures), len(positions) - 1]
total = len(captures) * (SETTLE + EXPOSURE)
for i0, i1 in zip(views, views[1:]):
    s = positions[i0 : i1 + 1] - positions[i0]
    path = vegam.SplineInterpolator(waypoints[i0 : i1 + 1], s, "not-a-knot")
    result = vegam.plan(path, joint_and_camera(), algorithm="toppra3", gridpoints=grid_of(s, []), raise_errors=True)
    total += result.trajectory.duration
print(f"{'stop':6s} {total:9.3f} {0:17.3f} {0:22.3f}..{0:.3f}")
