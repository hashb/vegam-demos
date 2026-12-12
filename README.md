# vegam demos

**[Open the demos](https://hashb.github.io/vegam-demos/)** · [Random bin picking](https://hashb.github.io/vegam-demos/bin-picking/)

Interactive browser demos of [vegam](https://github.com/hashb/vegam-topp3-dev),
a fast, jerk-limited time-optimal path parametrization library, compiled to
WebAssembly. Live at **https://hashb.github.io/vegam-demos/** (GitHub Pages,
served from `main`).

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

## Layout

- `bin-picking/`: the demo (`planner-core.js` runs in a worker and in Node.js).
- `wasm/`: prebuilt vegam and VAMP modules; see [`wasm/README.md`](wasm/README.md).
- `assets/`: GLB meshes of the UR5 and the items.
- `scripts/`: rebuild the WebAssembly modules and convert the meshes.

`node tests/planner-smoke.mjs` exercises both solvers, verifies the downward
tool axis and checks mode switching across release in Node.js.

Run `python3 -m http.server` from the repository root and open
[the local demo](http://localhost:8000/bin-picking/).

## Credits and licenses

- Item models: [YCB Object and Model Set](https://www.ycbbenchmarks.com/)
  (Calli et al.), Google 16k textured scans, CC BY 4.0, simplified and
  re-textured at 512 px.
- UR5 meshes: [ros-industrial/universal_robot](https://github.com/ros-industrial/universal_robot)
  (BSD), as packaged in VAMP's `resources/ur5`.
- [VAMP](https://github.com/KavrakiLab/vamp) (Apache-2.0, license in
  `wasm/vamp/LICENSE`), [three.js](https://threejs.org)
  (MIT), [uPlot](https://github.com/leeoniya/uPlot) (MIT),
  [Rapier](https://rapier.rs) (Apache-2.0), loaded from jsDelivr.
