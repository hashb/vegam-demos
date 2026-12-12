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

Each pick cycle is **one** vegam trajectory that only stops on the next item:

1. **Depart** in a straight line along the grasp normal, then straight up until
   the item clears the tote (inverse kinematics, Cartesian line within 0.5 mm).
2. **Transfer** to a release pose over the carton. The path is straight in joint
   space or goes over a via point, checked for collisions by
   [VAMP](https://github.com/KavrakiLab/vamp), with VAMP's RRT-Connect as the
   fallback (or always, from the panel). The held item and the cup are checked
   against the cell as spheres.
3. **Release on the fly**: the robot slows down around the release point but
   does not stop, and the item keeps the cup's velocity.
4. **Transfer** empty to above the next item, then **approach** in a straight line.

The waypoints become one path with blended corners
(`Path.blendedWaypoints`), and the limits change along it: TCP speed,
acceleration and jerk limits and a tighter joint jerk limit while carrying,
a speed limit on the straight approach and depart, full speed when empty.
Every vegam constraint takes a scale factor as a function of the path
position, which is how one solve covers all of it.

The panel turns each limit on and off. When you change one, the plots
show the cycle in progress re-timed with the new limits (dashed). The next
cycle uses them. Turn off blending to see the same cycle as a sequence of
rest-to-rest moves.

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

`node tests/planner-smoke.mjs` plans a cycle in Node.js with the worker's
code. Run the demo locally with any static server from the repository root, for example
`python3 -m http.server`, then open http://localhost:8000/bin-picking/.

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
