# vegam demos

Browser demos of [vegam](https://github.com/hashb/vegam-topp3-dev), a fast,
jerk-limited time-optimal path parametrization library, compiled to
WebAssembly. **[Open the demos](https://hashb.github.io/vegam-demos/)**
(GitHub Pages, served from `main`).

Everything runs client-side: planning in WebAssembly, three.js for the scene,
uPlot for the plots. The site is plain ES modules with no build step.

## Adhesive dispensing

![KUKA dispensing on a curved windshield](docs/adhesive-dispensing.png)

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

## Random bin picking

![Bin-picking demo](docs/bin-picking.png)

[`bin-picking/`](bin-picking/): a UR5 with a suction cup picks items from a
tote and drops them into a carton on a conveyor. Each cycle is one blended
path (`Path.blendedWaypoints`) whose limits change along it: TCP speed,
acceleration and jerk limits and a tighter joint jerk limit while carrying,
a speed limit on the straight approach and depart, full speed when empty. [VAMP](https://github.com/KavrakiLab/vamp)
checks collisions and [Rapier](https://rapier.rs) simulates the items.

The same path is timed by vegam (TOPPRA3, jerk-limited) and by TOPPRA
(second order). Compare motion time, solve time and peak tool jerk. Hover
or drag on the plots to inspect a pick.

## Palletizing

![Palletizing demo](docs/palletizing.png)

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

## Arc welding

![Arc welding demo](docs/arc-welding.png)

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

## Layout

- `adhesive-dispensing/`, `bin-picking/`, `palletizing/`, `arc-welding/`: the
  demos. Each `planner-core.js` runs in a web worker and in Node.js.
- `ext/`: C++ extensions built into the vegam module without changing vegam
  (dynamics, torque limits, suction grip, tool-frame limits). See
  [`ext/README.md`](ext/README.md).
- `wasm/`: prebuilt vegam and VAMP modules. See [`wasm/README.md`](wasm/README.md).
- `assets/`: GLB meshes of the robots, workpieces and items.
- `scripts/`: rebuild the WebAssembly modules and convert the meshes.
- `tests/`: Node.js checks, one per demo plus `dynamics.mjs` for the extensions.

```sh
for t in tests/*.mjs; do node "$t"; done   # run the tests
python3 -m http.server                     # then open http://localhost:8000/
```

## Credits and licenses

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
