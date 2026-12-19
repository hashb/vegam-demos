# vegam extensions for the demos

This directory shows how to extend [vegam](https://github.com/hashb/vegam-topp3-dev)
without changing it. It builds the `wasm/vegam/vegam.{js,wasm}` module used
by every demo from:

- vegam at the revision pinned in [`CMakeLists.txt`](CMakeLists.txt)
  (`VEGAM_REVISION`), as a library;
- vegam's own `bindings/wasm.cpp`, unchanged, so the JavaScript API documented
  in vegam's `docs/wasm.md` (`Path`, `Constraints`, `SerialChain`, `plan`)
  stays the same;
- the extensions here, which use only vegam's public C++ API: built-in
  constraints with callbacks (`constraint::JointTorque`,
  `constraint::JointTorqueRate`, `constraint::ToolVelocity`,
  `constraint::ToolAcceleration`, `constraint::ToolJerk`) and, for new
  constraints, `vegam::LinearConstraint` subclasses.

| File | Contents |
|---|---|
| [`robot_model.hpp`](robot_model.hpp) | `RobotModel`: URDF joints and link inertials, fixed links lumped into their parent, a payload on the tool frame, recursive Newton-Euler inverse dynamics, mass matrix, tool pose. Plain C++ and Eigen. |
| [`suction_grip.hpp`](suction_grip.hpp) | `SuctionGrip`: a `vegam::LinearConstraint` on the cup forces of a vacuum gripper holding the payload (pull and shear per cup, from the payload's linear and angular acceleration). |
| [`tray_friction.hpp`](tray_friction.hpp) | `TrayFriction` keeps the effective support acceleration within an eight-sided friction cone expressed in the tray frame. |
| [`tool_deflection.hpp`](tool_deflection.hpp) | Cutter compliance, a deflection-based path-speed limit, and a torque constraint with feed-dependent cutting load. |
| [`tool_frame.hpp`](tool_frame.hpp) | `ToolFrameKinematics`: the tool's velocity, acceleration and jerk expressed in the moving tool frame, through Taylor jets of the `RobotModel` chain. |
| [`image_velocity.hpp`](image_velocity.hpp) | `PinholeCamera` on the tool frame, and `ImageVelocity`: a `vegam::LinearConstraint` on the pixel speed of world points (motion blur). |
| [`module.cpp`](module.cpp) | The module: includes vegam's `bindings/wasm.cpp`, then a second `EMSCRIPTEN_BINDINGS(vegam_ext)` block. |
| [`shim.js`](shim.js) | Appended to `vegam.js` (`--post-js`): JavaScript methods with optional arguments, and the constraint methods on `Constraints.prototype`. |
| [`robots/ur5.js`](robots/ur5.js) | UR5 chain with approximate ROS-Industrial inertials, and its rated joint torques. |

## JavaScript API

The module adds to vegam's API. Arrays are numbers or `Float64Array`s, and
samples are flattened as in vegam (sample `i`, joint `j` at `[i * dof + j]`).

```js
import createVegam from '../wasm/vegam/vegam.js';
import { UR5_CHAIN, UR5_TORQUE_LIMITS } from '../ext/robots/ur5.js';
const vegam = await createVegam();

// A robot from URDF data: one entry per joint, with the <inertial> of its
// child link. Fixed joints are lumped into the previous body.
const model = vegam.RobotModel.fromChain(UR5_CHAIN);
// or: new vegam.RobotModel().addRevolute(xyz, rpy, axis, { mass, xyz, rpy, inertia }) ...
//     .addFixed(xyz, rpy, inertial)

model.setPayload(8, [0, 0, 0.15], [0.05, 0.05, 0.03]);  // kg, COM and inertia in the tool frame
model.setGravity([0, 0, -9.81]);                        // the default

const tau = model.inverseDynamics(q, qd, qdd);  // one or many samples
const M = model.massMatrix(q);                  // dof x dof, row-major
const T = model.toolPose(q);                    // 4x4 column-major

// Joint torque limits, symmetric or [lower, upper], with an optional scale
// along the path. Rigid-body dynamics only: friction is not modeled, so leave
// headroom in the limits.
limits.jointTorque(model, UR5_TORQUE_LIMITS);
limits.jointTorque(model, [lower, upper], { s: [...], v: [...] });
// d(tau)/dt limits (third order, selects TOPPRA3).
limits.jointTorqueRate(model, rateLimits, scale);

// Suction cups holding the model's payload: cup positions (x, y) in the tool
// frame (z into the payload), per-cup pull and shear limits [N].
const grip = new vegam.SuctionGrip(model, { cups: [[0.07, 0.045], ...], pull: 45, shear: 22 });
limits.suctionGrip(grip, scale);
grip.ratios(q, qd, qdd);  // per sample: pull / limit of each cup, then shear / limit
grip.wrench(q, qd, qdd);  // per sample: force and moment on the payload, tool frame
```

```js
// Limits on the tool's motion along its own axes (velocity, acceleration or
// jerk, symmetric), per axis or for all three, with a scale along the path.
// The model's tool frame is the frame the limits use: add fixed frames to the
// chain to choose it.
limits.toolFrameVelocity(model, 0.012, { axes: [0] }, scale);  // x only
limits.toolFrameAcceleration(model, [1, 1, 2]);
limits.toolFrameJerk(model, 5, {}, scale);
model.toolFrameStates(q, qd, qdd, qddd);  // per sample: position (world), then v, a, j in the tool frame

// Angular components about the tool axes, in rad/s and rad/s².
limits.toolAngularVelocity(model, 1.8);
limits.toolAngularAcceleration(model, 7);
```

```js
// A pinhole camera on the model's tool frame (z along the optical axis, x
// right, y down in the image), intrinsics in pixels.
const camera = new vegam.Camera(model, { fx: 4638, fy: 4638, cx: 1224, cy: 1024 });
// The image of each world point moves at most `limit` px/s, with a scale along the path.
limits.imageVelocity(camera, [[x, y, z], ...], blur / exposure, scale);
camera.project(q, qd, points);  // per sample, per point: u, v, du/dt, dv/dt, depth
```

The tool frame is the frame after the last joint of the chain (for
`UR5_CHAIN`, `tool0`, with z out of the flange). A constraint keeps a copy of
the model as it was when it was added, so a later `setPayload` does not change
it. To switch payloads along a path (empty, then carrying), add one torque
constraint per payload and turn each off where it does not apply with its
`scale` (a large factor).

### Path smoothing on given samples

vegam's `path.smooth(tolerance)` smooths within a tube on uniform samples it
picks itself. The extension adds an optional second argument, the path
positions to smooth on (vegam's C++ `smoothPath(path, tolerance, samples)`):

```js
const rounded = path.smooth(0.004, S);  // tolerance per joint (or one for all), samples
```

### Suction grip

`SuctionGrip` is a new constraint, a `vegam::LinearConstraint` subclass ported
from vegam's Python example `examples/mujoco_ur5e/suction.py`. The gripper
applies the wrench that moves the payload against gravity: force
`m (a - g)` plus the moment of the payload's angular acceleration and
velocity, which the Python example leaves out. This matters for large cases
and sheets. The cups share the wrench as a rigid plate on equally stiff cups
(the least-squares split): a moment about an in-plane axis peels the cups on
one side, and a moment about the tool axis adds shear. The wrench is
`a(s) s'' + b(s) s'^2 + c(s)` along a path, so the constraint is second order
with 6 variables. There is one row per cup for pull, and four per cup for
`|fx| + |fy| <= shear`.

The extension uses vegam's `constraint::JointTorque` with the RNEA as its
`inv_dyn` callback, so the limit checks and the solvers are vegam's own. `jointTorqueRate` passes the same RNEA to
`constraint::JointTorqueRate`, which differentiates it numerically.

### Tray friction

```js
// The model finishes at the tray centre with local +Z pointing upward.
limits.trayFriction(model, 0.19);
limits.trayFriction(model, 0.19, { s: [s0, s1, s2, s3], v: [16, 1, 1, 16] });
const support = model.toolSpecificForce(q, qd, qdd);  // three tray-axis values per sample
```

The tray needs to provide `Rᵀ(a − g)` per unit mass to keep a loose object
moving with it. The constraint bounds the in-plane component by the normal
component times the friction coefficient. Eight linear rows inscribe a
polygon in the circular cone, including positive normal support. The
position-dependent tray rotation applies to acceleration and gravity. A
scale of one gives the strict cone. A larger scale adds slack in multiples
of the level tray's static friction allowance for portions of a path where
the tray is empty.

### Cutter deflection and torque

```js
const cutter = new vegam.CutterCompliance(model, jointStiffness, cuttingCoefficient);
const engagement = { s: [lead, cutStart, cutEnd, exit], v: [0, 1, 1, 0] };
limits.toolDeflection(cutter, toleranceMetres, engagement);
limits.cuttingTorque(cutter, jointTorqueLimits, engagement);
const { compliance, displacement, processTorque } = cutter.states(q, qd, engagementPerSample);
```

`model` ends at the cutting point. `jointStiffness` is in N·m/rad for revolute
joints and N/m for prismatic joints. The translational Jacobian gives the
world-space compliance `C = J K⁻¹ Jᵀ`. The demo uses an illustrative cutting
force proportional to feed and opposite its direction. Deflection is linear
in path speed for a fixed path position, so its magnitude gives an exact
upper bound on squared path speed at each solver gridpoint. The motor torque
needed to oppose the cutting force is linear in path speed `s'`, which is not
linear in the solver's variable `s'^2`. The optional cutting torque constraint
replaces it with a tangent line, `s' <= s'^2/(2w) + w/2`, taken at the speed `w`
where that row binds at zero path acceleration. The bound is exact at constant
feed and conservative elsewhere, so the torque limit is never exceeded.
It assumes linear joint compliance and uses rounded UR5 stiffness estimates.
[UR5 stiffness model and contact-point Jacobian](https://www.mdpi.com/2075-1702/14/5/473)

### Tool-frame limits

vegam's `ToolVelocity`, `ToolAcceleration` and `ToolJerk` take a kinematics
callback that returns the tool's motion and limit it per axis. Their own
callbacks give it in the world frame. The extension passes one that rotates
it into the tool frame, `Rᵀv`, `Rᵀa`, `Rᵀj`, from the same Taylor-jet pass
that gives the world motion. No new constraint class is needed. The arc
welding demo caps only the speed along the seam this way, so the weave can
move the torch across the seam freely.

### Image-space velocity

Motion blur is how far a point moves across the sensor while the shutter is
open, so a blur budget of `b` pixels at an exposure `T` is a pixel speed
limit `b / T`. `ImageVelocity` bounds the pixel speed of each given world
point, seen by a pinhole camera on the tool frame. The pixel velocity
`d/dt (fx X / Z, fy Y / Z)` comes from the camera frame's pose and its first
derivative (the same Taylor jets as the tool-frame limits), and it is linear
in the joint velocities. Along a path it is `J(q) q'(s) s'`, so the
constraint is an exact upper bound on `s'^2` at each gridpoint, like vegam's
`ToolVelocityNorm`, and it is an `xbound` only. Unlike a tool speed limit it
includes the camera's rotation (a turn of `w` rad/s moves the image by about
`f w` px/s) and the depth of each point. The fly-by inspection demo limits
it in a window around each capture.

The limit holds at gridpoints: a window narrower than the grid spacing can
fall between them. The demo puts a gridpoint at each capture and several
across each window.

## Process wrench (`process_wrench.hpp`)

`limits.processTorque(model, limit, { force, moment }, engagement)` subclasses
`vegam::constraint::JointTorque` to add an external tool-frame wrench applied
by the robot against the workpiece along the path:

`τ = ID(q, q̇, q̈) + engagement(s) · J(q)ᵀ R(q) [force; moment]`.

Because the wrench depends only on `q(s)` and `s`, it adds directly to the
static torque term `c(s)` at every solver gridpoint without modifying vegam.
`model.wrenchTorque(q, force, moment?, engagement?)` evaluates the same
`J(q)ᵀ F` term in JavaScript for plotting and verification.

## Why include `bindings/wasm.cpp`

vegam's bindings keep their helpers (`ConstraintsJS`, `toVector`,
`piecewiseLinear`, the error wrapper) in an anonymous namespace, and embind
registers a class once. Two ways to add constraints to vegam's `Constraints`:

1. **Include it** (this directory): `module.cpp` compiles `bindings/wasm.cpp`
   as part of its own translation unit, so it can name `ConstraintsJS` and push
   to its public `items`. The extension registers free functions that take a
   `Constraints`, and `shim.js` adds them as methods on
   `Constraints.prototype`. About 300 lines, and the existing API is the
   very same code as vegam's own build.
2. **A separate binding layer**: copy or rewrite vegam's bindings in `ext/`.
   No reliance on internals, but the demos would carry a fork of the
   bindings that has to follow vegam's changes by hand.

Option 1 relies on `ConstraintsJS::items` and the helper names, which are not
a public interface. That is why vegam is pinned to one revision: moving the
pin is a deliberate change, checked by the tests below.

## Build

```bash
source /path/to/emsdk/emsdk_env.sh   # Emscripten 7.0.5
scripts/build-wasm.sh                # fetches vegam at VEGAM_REVISION from GitHub
scripts/build-wasm.sh ~/vegam        # or exports that revision from a local checkout
VAMP=0 scripts/build-wasm.sh ~/vegam # vegam only
```

Then record the revisions in [`wasm/README.md`](../wasm/README.md). By hand:

```bash
emcmake cmake -S ext -B build/ext -DEigen3_DIR=<eigen>/share/eigen3/cmake \
  [-DFETCHCONTENT_SOURCE_DIR_VEGAM=<vegam source at VEGAM_REVISION>]
cmake --build build/ext   # writes build/ext/wasm/vegam.{js,wasm}
```

## Tests

- `node tests/dynamics.mjs`: RNEA, payload, mass matrix and tool pose against
  Pinocchio for vegam's UR5e URDF (fixtures in `tests/fixtures/`, regenerated
  with `python tests/fixtures/make_dynamics_fixtures.py`), sanity checks on the
  UR5 model, and torque-limited plans (sampled torques stay within limits; a
  heavier payload takes longer).
- `node tests/palletizing-smoke.mjs`: the suction grip (static load sharing,
  payload force against the TCP's acceleration) and the palletizing planner
  (torque and grip limits hold, fixed limits are slower, untuned limits
  overload the cups).
- `node tests/welding-smoke.mjs`: tool-frame states against finite
  differences, and the arc welding planner (the travel speed stays on target
  with tool-frame limits and not without, arcs in order, no collisions).
- `node tests/inspection-smoke.mjs`: camera projection and pixel velocities
  against the kinematics and finite differences, and the inspection planner
  (images within the blur budget with the image-space limit, the camera
  speed cap slower and blurred where the camera pans, stop and go slowest).
- `node tests/lab-transport-smoke.mjs`: tilted tray forces, friction across a
  path-dependent scale, tool jerk and estimated water spillage.
- `node tests/drawing-smoke.mjs`, `node tests/drilling-smoke.mjs`,
  `node tests/two-robot-smoke.mjs`: the robot drawing, hole drilling (including
  process wrench torque) and two-robot synchronization demos.
- `node tests/planner-smoke.mjs` and `node tests/dispensing-smoke.mjs`: the
  existing demos, unchanged.
