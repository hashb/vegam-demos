<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/brand/vegam-logo-dark.svg">
  <img src="assets/brand/vegam-logo.svg" alt="vegam" height="56">
</picture>

# vegam demos

Browser demos of [vegam](https://github.com/hashb/vegam-topp3-dev), a fast,
jerk-limited time-optimal path parameterization library, compiled to
WebAssembly. **[Open the demos](https://hashb.github.io/vegam-demos/)**
(GitHub Pages, served from `main`).

The demos run client-side, with planning in WebAssembly and three.js for
the scenes. The site is plain ES modules with no build step.

[Open the interactive benchmarks](https://hashb.github.io/vegam-demos/benchmarks/)
to replay a UR5e transfer, inspect joint jerk and explore timing by grid size.
The [UR5e benchmark](benchmarks/ur5e/) compares vegam, TOPPRA Python and
two TOPPRA C++ builds from path construction through 2 ms position sampling.
Run [`make bench`](benchmarks/#reproduce) to measure all six workloads locally
with vegam source access, or `make bench-plots` to redraw all seven plots from
the published CSVs with just Make and [uv](https://docs.astral.sh/uv/).

## Demos

<table>
<tr>
<td width="42%" valign="top"><a href="https://hashb.github.io/vegam-demos/adhesive-dispensing/"><img src="docs/adhesive-dispensing.png" alt="KUKA dispensing on a curved windshield"></a></td>
<td valign="top">

### Adhesive dispensing

[Windshield bonding](https://hashb.github.io/vegam-demos/adhesive-dispensing/)
and [gearbox sealing](https://hashb.github.io/vegam-demos/adhesive-dispensing/#gearbox)
with a KUKA KR 210 L150. Draw a custom pattern on the glass and the demo maps
it onto the surface and solves inverse kinematics, so no poses are taught by
hand.

The same joint spline is timed twice with TOPPRA3: joint limits only, and
joint limits plus nozzle speed, acceleration and jerk limits. The pump runs at
the target speed times the target bead area, so a nozzle that slows down
leaves a thicker bead. The score is the fraction of the path within ±10% of
the target cross-section.

</td>
</tr>
<tr>
<td valign="top"><a href="https://hashb.github.io/vegam-demos/bin-picking/"><img src="docs/bin-picking.png" alt="Bin-picking demo"></a></td>
<td valign="top">

### Random bin picking

[`bin-picking/`](bin-picking/): a UR5 with a suction cup picks items from a
tote and drops them into a carton on a conveyor. Each cycle is one blended
path (`Path.blendedWaypoints`) whose limits change along it: TCP speed,
acceleration and jerk limits and a tighter joint jerk limit while carrying,
a speed limit on the straight approach and depart, full speed when empty. [VAMP](https://github.com/KavrakiLab/vamp)
checks collisions and [Rapier](https://rapier.rs) simulates the items.

The same path is timed by vegam (TOPPRA3, jerk-limited) and by TOPPRA
(second order). Compare motion time, solve time and peak tool jerk. Hover
or drag on the plots to inspect a pick.

</td>
</tr>
<tr>
<td valign="top"><a href="https://hashb.github.io/vegam-demos/palletizing/"><img src="docs/palletizing.png" alt="Palletizing demo"></a></td>
<td valign="top">

### Palletizing

[`palletizing/`](palletizing/): a UR5 with a four-cup vacuum gripper stacks
cases of mixed mass (up to 7 kg) onto a pallet. Three ways to time the same
paths:

- **Torque + grip**: joint torque limits from a Newton-Euler model with the
  case's mass and inertia, and a suction grip constraint on each cup's pull
  and shear. Each case gets the speed it can take.
- **Fixed**: joint acceleration and jerk scaled down once for the heaviest
  case at the hardest placement.
- **Untuned**: the robot's fastest limits without the payload. Heavy cases
  overload the cups and fall.

Moves are checked for collisions against the conveyor, the pallet and the
stack, and raised until clear.

</td>
</tr>
<tr>
<td valign="top"><a href="https://hashb.github.io/vegam-demos/arc-welding/"><img src="docs/arc-welding.png" alt="Arc welding demo"></a></td>
<td valign="top">

### Arc welding

[`arc-welding/`](arc-welding/): a FANUC M-20iA welds five fillet seams on a
bracket in one blended plan, with air moves between the seams. The arc comes
on at a fixed travel speed, and `trajectory.timeAtPathPosition` gives the arc
on and off times. Three ways to cap the travel speed:

- **Torch frame**: a speed limit along the seam only, in the torch frame,
  plus a torch jerk limit. The weave moves the torch across the seam freely,
  so the speed along it stays on target.
- **TCP speed**: vegam's world-frame TCP speed limit. The weave counts toward
  the cap, so travel along the seam drops.
- **Joints only**: joint velocity scaled per seam so each seam takes as long
  as at the travel speed. Travel speed varies with the arm's pose.

The bead is colored by travel speed against the target. Change the travel
speed, the weave and stitch welding, and see where the speed dips and which
limit is binding.

</td>
</tr>
<tr>
<td valign="top"><a href="https://hashb.github.io/vegam-demos/inspection/"><img src="docs/inspection.png" alt="Fly-by inspection demo"></a></td>
<td valign="top">

### Fly-by inspection

[`inspection/`](inspection/): a UR5 carries a camera over a circuit board and
takes eleven images in one plan. An image blurs by the distance the scene
moves on the sensor during the exposure, which depends on the camera's turn
and the depth of the scene as well as its speed. Three ways to time the
tour:

- **Image speed**: an image-space velocity constraint in the extension
  limits how fast points across the image move on the sensor, in a window
  around each capture. Full speed in between.
- **Camera speed**: vegam's tool speed limit at each capture, set for a flat
  target straight ahead. It blurs where the camera pans and is slower than
  needed elsewhere.
- **Stop and go**: stops and settles at each capture.

`trajectory.timeAtPathPosition` gives the trigger times, and each image is
rendered from the planned motion over the exposure. Change the exposure, the
allowed blur and the window.

</td>
</tr>
<tr>
<td width="42%" valign="top"><a href="machine-tending/"><img src="docs/previews/machine-tending.webp" alt="A UR5 lowering a blank into the fixture of a CNC machine"></a></td>
<td valign="top">

### Machine tending

[`machine-tending/`](machine-tending/) runs a UR5 through loading, machining,
unloading and returning to the infeed. Orange marks the doorway and interior
zone, where the tool is capped at 0.22 m/s and 0.75 m/s². VAMP checks the
blended motions, including the exterior move with the shutter closed.
The RNEA torque model includes the selected blank mass during the load and
unload moves.

The exterior move uses vegam's `duration` to finish as the shutter opens,
with motion rounded to 4 ms controller ticks. Compare **Paced to CNC** against
**Rush & wait** (running the exterior move at minimum time and waiting idle
at the closed shutter), and inspect the synchronized timeline, doorway tool
speed, and per-joint torque.

</td>
</tr>
<tr>
<td width="42%" valign="top"><a href="lab-transport/"><img src="docs/previews/lab-transport.webp" alt="A UR5 holding a powered 20 mL pipette over a laboratory bench"></a></td>
<td valign="top">

### Lab transport

1. [Pipette transfer](lab-transport/) draws 20 mL of water, carries it to a
   second beaker, dispenses and returns empty. Compare joint limits alone
   with `ToolJerkNorm` applied at the glass nozzle tip (515 mm below the
   flange). The plots show tip jerk and tip acceleration during the loaded
   transfer; the drop cue uses an illustrative threshold for sustained tip jerk.
2. [Tube rack](lab-transport/rack.html) carries six open tubes to an analyzer
   dock. Compare joint limits alone with a tray-frame friction cone and a
   tool jerk limit. The plots show lateral tray acceleration against the moving
   friction cone and liquid wave height at the 3.5 mm tube rim.

</td>
</tr>
<tr>
<td width="42%" valign="top"><a href="https://hashb.github.io/vegam-demos/robot-milling/"><img src="docs/previews/robot-milling.webp" alt="UR5 milling a clamped panel"></a></td>
<td valign="top">

### Robot milling

[Mill six passes](https://hashb.github.io/vegam-demos/robot-milling/) across
a panel with a UR5. The planner estimates how far the cutter deflects under
load from the arm's pose, joint stiffness and feed rate. It accounts for
cutting forces in the joint torque limits.

Compare two fixed feeds with an adaptive feed that slows down where the
arm flexes most. Adjust the tolerance and inspect the predicted error map,
or scrub the timeline to see how the compliance ellipsoid changes.

</td>
</tr>
<tr>
<td width="42%" valign="top"><a href="https://hashb.github.io/vegam-demos/spray-painting/"><img src="docs/previews/spray-painting.webp" alt="UR5 spray painting a curved car door on a paint stand"></a></td>
<td valign="top">

### Spray painting

[Spray paint a car door](https://hashb.github.io/vegam-demos/spray-painting/) with
a UR5. Compare joint limits alone with a tool-frame speed limit across
the door and a nozzle jerk limit through the turns. The valve opens and closes
at the planned times when the nozzle crosses the edges of the spray area.

Change the pass spacing, spray speed, and corner tolerance. A Gaussian spray
model estimates the coating thickness and shows where it meets the target.

</td>
</tr>
<tr>
<td width="42%" valign="top"><a href="https://hashb.github.io/vegam-demos/motion-control-filming/"><img src="docs/previews/motion-control-filming.webp" alt="Robot camera filming a strawberry splashing into milk"></a></td>
<td valign="top">

### Motion-control filming

[Film a strawberry splash](https://hashb.github.io/vegam-demos/motion-control-filming/)
with a UR5 camera rig. Compare **Cue-timed** (`duration` scaling to hit the
selected splash cue), **Fastest sharp** (earliest feasible cue under image-space
blur, angular rate, and tool jerk caps), and **Joints only** (unconstrained).

Watch the robot cell and cinema camera feed side by side. The camera view
simulates motion blur from image-space velocity at the subject, and the plots
show camera blur and tool jerk against their limits.

</td>
</tr>
<tr>
<td width="42%" valign="top"><a href="https://hashb.github.io/vegam-demos/robot-drawing/"><img src="docs/previews/robot-drawing.webp" alt="UR5 drawing a portrait on a tilted drafting easel"></a></td>
<td valign="top">

### Robot drawing

[Draw a portrait, sketch, or uploaded photo](https://hashb.github.io/vegam-demos/robot-drawing/)
with a UR5 on a tilted easel. Sketch directly in the browser or upload an
image (client-side Sobel edge detection traces it into vector strokes).

Compare **Blended** (one `Path.blendedWaypoints` solve with path-varying pen
speed on paper, fast pen-up arches, and `ToolJerkNorm` anti-chatter),
**Rest-to-rest** (stopping to lift and lower between every stroke), and
**Joints only** (no pen-speed cap). Ink weight varies with actual pen speed so
uneven motion shows up directly on the board.

</td>
</tr>
<tr>
<td width="42%" valign="top"><a href="https://hashb.github.io/vegam-demos/hole-drilling/"><img src="docs/previews/hole-drilling.webp" alt="UR5 drilling rivet holes in a curved aircraft fuselage skin"></a></td>
<td valign="top">

### Hole drilling

[Drill a rivet grid](https://hashb.github.io/vegam-demos/hole-drilling/)
across a curved aircraft fuselage skin with a UR5. Tool-frame velocity limits
hold a steady plunge feed along the changing surface normal with minimal
lateral motion, while the process wrench extension enforces
`τ = ID(q, q̇, q̈) + J(q)ᵀ F(s)` under axial drill thrust.

Compare **Blended** against **Rest-to-rest** and **Joints only**, adjust
thrust force, plunge feed, and hole count, and inspect total vs per-hole cycle
time and peak joint torque during plunges.

</td>
</tr>
<tr>
<td width="42%" valign="top"><a href="https://hashb.github.io/vegam-demos/two-robot-sync/"><img src="docs/previews/two-robot-sync.webp" alt="Two UR5 arms transferring a rigid composite panel together"></a></td>
<td valign="top">

### Two-robot sync

[Carry a rigid composite panel with two UR5 arms](https://hashb.github.io/vegam-demos/two-robot-sync/)
over a center fixture. Compare four coordination strategies:

- **Coupled 12-DOF**: one 12-joint blended path so both arms share `s(t)` continuously.
- **Step-synced**: per-segment `duration` stretching so every sync waypoint lines up via `timeAtPathPosition`.
- **End-synced**: overall `duration` stretching so both start and arrive together while drifting mid-transfer.
- **Independent**: unsynced time-optimal plans that visibly strain and tear the shared panel.

</td>
</tr>
</table>

## Layout

- `adhesive-dispensing/`, `bin-picking/`, `palletizing/`, `arc-welding/`,
  `inspection/`, `machine-tending/`, `lab-transport/`, `robot-milling/`,
  `spray-painting/`, `motion-control-filming/`, `robot-drawing/`,
  `hole-drilling/`, `two-robot-sync/`: the demos. The planners run
  in web workers and in Node.js.
- `shared/`: shared demo layout styles and uPlot chart helpers.
- `examples/`: each demo's planning as a standalone C++ program and Python
  script. See [`examples/README.md`](examples/README.md).
- `ext/`: C++ extensions built into the vegam module without changing vegam
  (dynamics, torque limits, process wrench, suction grip, tool-frame limits,
  image-space velocity, tray friction, tool deflection). See [`ext/README.md`](ext/README.md).
- `wasm/`: prebuilt vegam and VAMP modules. See [`wasm/README.md`](wasm/README.md).
- `assets/`: GLB meshes of the robots, workpieces and items.
- `scripts/`: rebuild the WebAssembly modules and convert the meshes.
- `tests/`: Node.js checks, one per demo plus `dynamics.mjs` for the extensions.

```sh
for t in tests/*.mjs; do node "$t"; done   # run the tests
python3 -m http.server                     # then open http://localhost:8000/
```

## Credits and licenses

- The [benchmark suite](benchmarks/) uses the [Apache 2.0 license](benchmarks/LICENSE).
- Windshield from the National Crash Analysis Center at George Washington
  University via [NHTSA](https://www.nhtsa.gov/crash-simulation-vehicle-models).
  Gearbox built with [bd_warehouse](https://github.com/gumyr/bd_warehouse)
  components. See [assets/workpieces](assets/workpieces/README.md).
- KUKA KR 210 L150 from [ROS-Industrial kuka_experimental](https://github.com/ros-industrial/kuka_experimental/tree/8d9292b04a22628b1b78d989e2ddd3abb913bf92/kuka_kr210_support)
  (BSD). See [assets/kr210l150](assets/kr210l150/README.md).
- FANUC M-20iA from [ROS-Industrial fanuc](https://github.com/ros-industrial/fanuc/tree/d8f42bd73584b255df87098395512538882caea1/fanuc_m20ia_support)
  (BSD). See [assets/m20ia](assets/m20ia/README.md).
- UR5 from [ros-industrial/universal_robot](https://github.com/ros-industrial/universal_robot)
  (BSD), as packaged in VAMP.
- Items from the [YCB Object and Model Set](https://www.ycbbenchmarks.com/)
  (Calli et al.), CC BY 4.0, simplified and re-textured.
- [VAMP](https://github.com/KavrakiLab/vamp) (Apache-2.0, `wasm/vamp/LICENSE`),
  [three.js](https://threejs.org) (MIT), [uPlot](https://github.com/leeoniya/uPlot)
  (MIT) and [Rapier](https://rapier.rs) (Apache-2.0), loaded from jsDelivr.
