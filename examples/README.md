# C++ and Python examples

Each browser demo, as a short C++ program and a short Python script that plan
the same motion with [vegam](https://github.com/hashb/vegam-topp3-dev) and
print the same comparison the demo shows. They cover the planning only: no
scene, no inverse kinematics, no collision checks. Each one reads the demo's
joint path (and its robot) from [`data/`](data/), sets the same limits, plans
the same variants and prints a table.

| Example | Demo | What it shows | C++ | Python |
|---|---|---|---|---|
| `adhesive_dispensing` | [Adhesive dispensing](../adhesive-dispensing/) | Cubic spline at arc length; nozzle speed, acceleration and jerk limits (`ToolVelocityNorm`, `ToolAccelerationNorm`, `ToolJerkNorm`) for an even bead, against joint limits and a speed override | 1 s | 4 s |
| `arc_welding` | [Arc welding](../arc-welding/) | Travel speed along the seam in the torch frame (`ToolVelocity`, `ToolJerk` with `axes`) against the same limits on the TCP norm, and joint limits | 1 s | 4 s |
| `bin_picking` | [Random bin picking](../bin-picking/) | One blended path whose limits change along it (a `scale(s)` on each constraint); TOPPRA3 against TOPPRA | 1 s | 4 s |
| `hole_drilling` | [Hole drilling](../hole-drilling/) | Feed limits per axis of the drill frame; a joint torque limit with the drilling wrench added (a new constraint); blended against rest to rest | 8 s | 50 s |
| `inspection` | [Fly-by inspection](../inspection/) | `ImageVelocity`, a new constraint on the pixel speed of points across a camera image (motion blur), against a TCP speed limit and stop and go | 7 s | 19 s |
| `lab_pipette` | [Lab transport](../lab-transport/) | Jerk limit at a tool tip 0.5 m from the flange (`ToolJerkNorm`) | 0.1 s | 1 s |
| `lab_tube_rack` | [Lab transport](../lab-transport/) | `TrayFriction`, a new constraint: the tray's acceleration within a friction cone | 0.2 s | 2 s |
| `machine_tending` | [Machine tending](../machine-tending/) | Joint torque limits with and without a payload (`JointTorque`); a slow zone in the machine's doorway; `duration` to stretch a move to a fixed time | 4 s | 18 s |
| `motion_control_filming` | [Motion-control filming](../motion-control-filming/) | Camera angular velocity and acceleration, image speed; `duration` to hit a pose at a cue time | 0.2 s | 2 s |
| `palletizing` | [Palletizing](../palletizing/) | Joint torque limits with a 7 kg case and `SuctionGrip`, a new constraint on the cups' pull and shear, against scaled joint limits | 1 s | 7 s |
| `robot_drawing` | [Robot drawing](../robot-drawing/) | Pen speed with a scale for strokes and lifts; one blended path against one plan per move | 16 s | 100 s |
| `robot_milling` | [Robot milling](../robot-milling/) | Feed rate in the spindle frame; `ToolDeflection`, a new constraint on the cutter's deflection from the arm's compliance | 6 s | 27 s |
| `spray_painting` | [Spray painting](../spray-painting/) | Gun speed along the passes in the nozzle frame against scaled joint speeds | 1 s | 7 s |
| `two_robot_sync` | [Two-robot sync](../two-robot-sync/) | Two arms carrying one panel: one 12-joint path, segment by segment with `duration`, or end to end | 1 s | 2 s |

Times are on one core of a cloud machine, Release build. The Python
examples call back into Python (numpy) for the robot model on every check of a
tool or torque limit, which makes them slower; see [Notes](#notes).

## Running the C++ examples

From the repository root, with CMake 3.16 or later and a C++17 compiler:

```sh
cmake -S examples/cpp -B build/examples -DCMAKE_BUILD_TYPE=Release
cmake --build build/examples --parallel
./build/examples/palletizing
```

CMake fetches vegam at the revision the demos' WebAssembly module is built
from (`VEGAM_REVISION` in [`ext/CMakeLists.txt`](../ext/CMakeLists.txt)), and
nlohmann/json if it is not installed. To build against a local vegam
checkout at that revision instead, add
`-DFETCHCONTENT_SOURCE_DIR_VEGAM=/path/to/vegam`.

The examples use the C++ extensions in [`ext/`](../ext/) (robot model and
dynamics, tool-frame kinematics, suction grip, tray friction, image velocity,
tool deflection, process wrench), the same code the browser demos run.
[`cpp/common.hpp`](cpp/common.hpp) has the few helpers they share: loading a
data file, a `RobotModel` from the data's chain, the tool point's motion as
callbacks for vegam's tool constraints, limits that change along the path, and
sampling.

## Running the Python examples

The Python examples need vegam's Python package, `pyvegam`, built from the
vegam sources (the `pyvegam` on PyPI is an unrelated project), and numpy.
Python 3.10 or later:

```sh
python3 -m venv .venv && . .venv/bin/activate
pip install /path/to/vegam            # a vegam checkout at VEGAM_REVISION
python examples/python/palletizing.py
```

vegam has no robot model of its own: tool and torque constraints take
callbacks. [`python/common.py`](python/common.py) has a small numpy
`RobotModel` for them (forward kinematics, tool velocity, acceleration and
jerk, recursive Newton-Euler inverse dynamics), checked against Pinocchio on
the UR5e. Any other library, Pinocchio for example, works the same way. New
constraints (suction grip, tray friction, image velocity, tool deflection,
process torque) are subclasses of `vegam.constraint.LinearConstraint` written
in the example that uses them, or in `common.py` when several do.

## Data files

[`data/`](data/) holds one JSON file per demo: the robot as a chain of URDF
joints (origin, axis, link inertials), the joint waypoints, and what the demo
needs to set its limits (segments, holes, passes, captures). They are written
by [`export_paths.mjs`](export_paths.mjs), which imports each demo's own path
code and runs it in Node.js:

```sh
node examples/export_paths.mjs
```

Run it again after changing a demo's path. Numbers are rounded to 10
significant digits.

## Notes

- **Agreement with the browser demos.** Most examples print the demo's numbers
  to the last digit shown. Where they differ, it is by a fraction of a
  percent: the data files are rounded, and vegam's final limit check (which
  tightens the plan where samples between gridpoints go over a limit) reacts
  to differences in the last bits of floating point. The same plan in C++,
  WebAssembly and Python can then end a few milliseconds apart (for example
  22.164 s in C++ against 22.156 s in the browser and in Python for spray
  painting, or 26.224 s against 26.256 s in Python for robot drawing). With
  that check turned off (`enforcement.enabled = false`) the three agree.
- **Robot milling in Python.** The C++ `CuttingTorque` adds the torque that
  resists the cutting force, which is proportional to the path speed s'.
  vegam's Python `JointTorque` has no hook for a term in s', so the Python
  version limits the torque of the robot's dynamics only. Its fixed fast run
  is then faster than in C++ (39.98 s against 46.34 s) and goes over the
  torque rating, which the table shows.
- **Python speed.** vegam calls a Python constraint with every gridpoint at
  once, so `common.JointTorque` computes the dynamics of all of them in one
  batched numpy call; vegam's built-in `JointTorque` calls back once per point
  and is several times slower here. Most of the remaining time goes to the
  final limit check, which evaluates each callback at every sample.
