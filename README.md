# vegam demos

**[Open the demos](https://hashb.github.io/vegam-demos/)** · [Windshield bonding](https://hashb.github.io/vegam-demos/adhesive-dispensing/) · [Gearbox sealing](https://hashb.github.io/vegam-demos/adhesive-dispensing/#gearbox) · [Random bin picking](https://hashb.github.io/vegam-demos/bin-picking/) · [Palletizing](https://hashb.github.io/vegam-demos/palletizing/)

Interactive browser demos of [vegam](https://github.com/hashb/vegam-topp3-dev),
a fast, jerk-limited time-optimal path parametrization library, compiled to
WebAssembly. Live at **https://hashb.github.io/vegam-demos/** (GitHub Pages,
served from `main`).

## Adhesive dispensing

![KUKA dispensing on a curved windshield](docs/adhesive-dispensing.png)

[`adhesive-dispensing/`](adhesive-dispensing/) shows a KUKA KR 210 L150
following a 2010 Toyota Yaris windshield or sealing the cover flange of
an open reduction gearbox. Try **Draw custom pattern** on the glass. Drag
to sketch or tap to connect points, then choose **Plan & run**. The demo
samples and smooths the stroke, maps it onto the curved surface and solves
inverse kinematics. The nozzle follows the surface normal at a 12 mm gap.
No robot poses need to be taught by hand.

The [gearbox](https://hashb.github.io/vegam-demos/adhesive-dispensing/#gearbox) opens in close-up. Choose **Cover seal** or **Inner seal**
to trace one complete loop inside the bolt holes at a 4 mm nozzle gap.
The cube button shows the whole cell at the same scale as the glass.

![Cover seal on the open gearbox](docs/gearbox.png)

vegam times the same six-axis joint spline twice with TOPPRA3. Both runs
limit joint velocity, acceleration and jerk. **Tool-space constraints** also
cap nozzle speed, acceleration (1.8 m/s²) and jerk (18 m/s³). The faster
profile is slowed uniformly to match cycle times, so both passes use the
same adhesive volume. Drag on the speed chart and switch profiles to
inspect the same spot. The top view hides the arm to reveal the whole bead.

The simulated pump runs at the selected target speed multiplied by the target
bead area (40 mm² on the glass or 8 mm² on the gearbox).
In each roughly 5 mm section, deposited volume divided by surface distance
estimates the bead cross-section. The score is the fraction of path length
within ±10% of the target, including starts and stops. A speed cap cannot
guarantee constant speed through tight turns. Try raising the target on
the windshield perimeter to see where extra material builds up.

The robot uses ROS-Industrial link meshes, transforms, joint travel and
speed limits. The fixtures, applicator, acceleration and jerk limits are
illustrative. Bead width is enlarged and clipped for visibility. The model
does not simulate adhesive spreading, overlaps, valve transients or collision
clearance. The demo runs entirely in the browser.

## Random bin picking

![Bin-picking demo](docs/bin-picking.png)

[`bin-picking/`](bin-picking/): a UR5 with a suction cup picks textured items
from a tote and drops them into a shipping carton on a conveyor.

### Compare vegam and TOPPRA

The worker plans one geometric path and times it twice with the same enabled
joint and tool velocity and acceleration limits. Both algorithms run in the
bundled vegam WebAssembly module.

- **vegam** uses TOPPRA3 with configurable joint and Cartesian jerk limits.
- **TOPPRA** uses second-order reachability analysis with piecewise constant
  path acceleration. It can complete a pick faster, but acceleration can jump
  between intervals.

Switch planners during playback to stay at the same point on the path. The
comparison shows motion time, solver compute time and peak tool jerk while
carrying. Estimated throughput includes a 150 ms grip and excludes refill
and planning delays. It is only shown for complete pick-to-pick cycles.

The jerk plots and peak values use the change in the acceleration vector over
**4 ms** for both profiles. Analytic jerk within a TOPPRA interval would miss
the acceleration jumps at its boundaries. The measured peaks depend on the
sampling window. The initial empty approach reports its whole-motion peak.

The demo follows the documentation’s light and dark palettes. The theme
button in the header saves a separate preference for the demos.

### Inspect a pick

- Hover over a plot to freeze the simulation and read the values. Drag to
  zoom all visible plots together. Reset zoom or press Escape to leave the
  selection. A manual pause stays in effect.
- Click a plot to expand it, or choose **Inspect** to jump to the larger of
  the two measured jerk peaks. Drag to zoom, use the + and − buttons, or
  double-click to fit.
- Overlay the two tool profiles against elapsed time. Each curve starts at
  zero. **Carry only** ends each at its own release. Shading and limit lines
  follow the active planner. The joint tab shows all six active joints,
  with derivatives normalized by their configured limits.
- Change a limit to preview the new settings as dashed traces on the current
  waypoints. The next plan uses those settings. Path and grasp changes take
  effect on the next planned grasp.

### How a cycle works

With **Top-down carry** on, the cup approaches a nearly level surface
vertically and points down through release. Rotation around the tool axis
remains free. The UR5 wrist constraints are affine on the selected IK branch,
so straight joint segments and blends preserve them. The planner projects
intermediate RRT waypoints onto this branch and rechecks the path. An extra
vertical waypoint after release prevents the return blend from tilting the
cup early. With the switch off, the approach follows the surface normal.

1. **Depart** in a straight line along the cup axis, then straight up until
   the item clears the tote (inverse kinematics, Cartesian line within 0.5 mm).
2. **Transfer** to a release pose over the carton. The path is straight in joint
   space or goes over a via point, checked for collisions by
   [VAMP](https://github.com/KavrakiLab/vamp), with VAMP's RRT-Connect as the
   fallback. The panel can also prioritize RRT-Connect. The held item and
   the cup are checked against the cell as spheres.
3. **Release on the fly**: the robot slows down around the release point but
   does not stop, and the item keeps the cup's velocity.
4. **Transfer** empty to above the next item, then **approach** in a straight line.

The waypoints become one path with blended corners
(`Path.blendedWaypoints`), and the limits change along it: TCP speed,
acceleration and jerk limits and a tighter joint jerk limit while carrying,
a speed limit on the straight approach and depart, full speed when empty.
Every vegam constraint takes a scale factor as a function of the path
position, which is how one solve covers all of it.

Turn off blending to see the same cycle as a sequence of rest-to-rest moves.

Physics ([Rapier](https://rapier.rs)) drops the items and decides what is
graspable: the next item is the highest surface facing up with room for the
cup. Planning runs in a web worker while the robot moves.

### Why not viser

[viser](https://github.com/nerfstudio-project/viser) renders in the browser but
the scene is driven by a Python server, which GitHub Pages cannot host. Here
everything (planning, physics, rendering) runs client-side: three.js for the
scene, uPlot for the plots, and the planners as WebAssembly. The site is plain
ES modules with no build step.

## Palletizing

![Palletizing demo](docs/palletizing.png)

[`palletizing/`](palletizing/): a UR5 with a four-cup vacuum gripper stacks
cases from a conveyor onto a pallet, layer by layer. By default every case
has its own random mass, a whole number of kilograms up to 7 kg (150% of the
UR5's rated 5 kg payload), printed on the case (in red over 5 kg). Turn off
mixed weights to give every case the same mass. Change the pattern (column
or interlocked layers) and the stack height (1 to 4 layers). The cell is scaled to the UR5's 0.85 m reach. It stands in
for a UR20 palletizing full-size cases.

Fixed joint velocity and acceleration limits have to be tuned for the
heaviest case at the hardest placement. Every lighter case and closer
placement then runs slower than it needs to. Three ways to time the same
paths:

- **Torque + grip** gives vegam the dynamics. Joint torque limits use the
  case's mass and inertia in a recursive Newton-Euler model
  (`jointTorque`). A suction grip constraint keeps each cup's pull and shear
  within its limit while carrying (`suctionGrip`). Each case and placement
  gets the speed it can take. Friction and motor torque-speed derating are
  optional.
- **Fixed** scales the robot's joint acceleration and jerk limits down once.
  The scale is the largest at which a 7 kg case stays within the torque and
  cup limits at the near and far corners of the bottom and top layers. The
  demo tunes it by bisection whenever the cell changes.
- **Untuned** uses the robot's fastest joint limits without the payload.
  Heavy cases ask for more torque than the motors have. A case falls when a
  cup goes over its limit and slides off onto the floor if it lands on the
  conveyor or the pallet. The robot makes a protective stop (the view
  flashes red), goes to its home pose, and then picks the next case for the
  same place on the pallet.

A cycle is two moves, each one blended vegam solve. The carry move lifts
straight up, transfers and lowers straight down to the placement. The return
move comes back empty. The transfer is as low as it can be without a
collision: [`palletizing/collision.js`](palletizing/collision.js) models the
arm as capsules and the gripper and case as boxes, and the planner checks the
blended path of each move against the conveyor, the pallet and the cases
already stacked, raising the transfer until nothing touches. The case keeps
2 cm over the boxes under it and may only touch what it rests on. The robot stops to place and to pick, so the payload
changes between moves, not within one. The torque plot normalizes each joint
by its rated torque and highlights the binding joint. The grip plot shows the
most loaded cup's pull and shear. The panel shows cases per minute for the
whole pallet, the mean cycle time per layer, and cases per minute against
case mass. A second worker plans every placement for these charts.

The dynamics and the cup constraint are C++ extensions in [`ext/`](ext/),
built into the vegam module without changing vegam. Inertias are approximate
(ROS-Industrial UR5). Friction, derating, cup limits and accelerations are
illustrative. The arm is not collision-checked against the stack. The
straight moves and transfer height keep the case clear of it.

## Layout

- `adhesive-dispensing/` uses a web worker for the KUKA joint paths and both timing profiles.
- `bin-picking/`: the demo (`planner-core.js` runs in a worker and in Node.js).
- `palletizing/`: the demo (`planner-core.js` runs in a worker and in Node.js).
- `ext/`: C++ extensions of vegam (RNEA dynamics, joint torque limits) built
  into the vegam module, against an unchanged vegam; see [`ext/README.md`](ext/README.md).
- `wasm/`: prebuilt vegam and VAMP modules; see [`wasm/README.md`](wasm/README.md).
- `assets/`: GLB meshes of the robots, workpieces and items.
- `scripts/`: rebuild the WebAssembly modules and convert the meshes.

`node tests/planner-smoke.mjs` exercises both solvers, verifies the downward
tool axis and checks mode switching across release in Node.js.

`node tests/dispensing-smoke.mjs` checks the preset and custom paths, tool
alignment, speed, timing, volume, joint travel and profile switching.

`node tests/dynamics.mjs` checks the extension's inverse dynamics against
Pinocchio and plans with joint torque limits.

`node tests/palletizing-smoke.mjs` checks the suction grip constraint, that
the palletizing plans stay within their torque and cup limits, and that every
cycle of both patterns clears the cell and the stack.

Run `python3 -m http.server` from the repository root and open
[the local demos](http://localhost:8000/).

## Credits and licenses

- Windshield from the National Crash Analysis Center at George Washington
  University via [NHTSA](https://www.nhtsa.gov/crash-simulation-vehicle-models).
  Gearbox CAD assembly built with [bd_warehouse](https://github.com/gumyr/bd_warehouse)
  components, inspired by the [Universal Robots dispensing example](https://www.universal-robots.com/industries/automotive-manufacturing/glue-adhesive-application/).
  See [workpiece scale, provenance and conversion](assets/workpieces/README.md).
- KUKA KR 210 L150 meshes and kinematics from
  [ROS-Industrial kuka_kr210_support](https://github.com/ros-industrial/kuka_experimental/tree/8d9292b04a22628b1b78d989e2ddd3abb913bf92/kuka_kr210_support).
  See [asset provenance and conversion notes](assets/kr210l150/README.md).
- Item models: [YCB Object and Model Set](https://www.ycbbenchmarks.com/)
  (Calli et al.), Google 16k textured scans, CC BY 4.0, simplified and
  re-textured at 512 px.
- UR5 meshes: [ros-industrial/universal_robot](https://github.com/ros-industrial/universal_robot)
  (BSD), as packaged in VAMP's `resources/ur5`.
- [VAMP](https://github.com/KavrakiLab/vamp) (Apache-2.0, license in
  `wasm/vamp/LICENSE`), [three.js](https://threejs.org)
  (MIT), [uPlot](https://github.com/leeoniya/uPlot) (MIT),
  [Rapier](https://rapier.rs) (Apache-2.0), loaded from jsDelivr.
