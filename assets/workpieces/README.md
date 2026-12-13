# Dispensing workpieces

Both GLBs use metres. The demo rotates and translates the meshes into their
fixtures. Switching to a close-up changes the camera without scaling the part.

## 2010 Toyota Yaris windshield

The [NHTSA vehicle models collection](https://www.nhtsa.gov/crash-simulation-vehicle-models)
distributes the [Yaris archive](https://static.nhtsa.gov/nhtsa/downloads/NRD/Research/pre-2026/Yaris.tar.gz).
Credit goes to the National Crash Analysis Center at George Washington
University. The model is version 2.g, documented in NCAC 2012-W-005.
The source header requests acknowledgement and disclaims responsibility
for simulation results. Its geometry represents an engineering model of the
vehicle. The archive specifies millimetres.

`yaris.glb` contains the 10,530 nodes and 20,654 triangles from shell part
2000023, with quads split into triangles. It spans 1,313 × 913 mm in its
best-fit plane, with 70 mm total depth normal to that plane. These are
projected spans rather than tape measurements along the glass. The mesh
represents a single shell surface. The tint and black border are illustrative.

`glass.js` contains simplified edge contours and coefficients for a smooth
height fit in the fixture frame. The fit differs from the mesh nodes by
0.10 mm RMS and 0.48 mm maximum. The planner samples the fit for tip
positions and surface normals. The renderer uses the shell triangles.

## Open gearbox

The [Universal Robots application photo](https://www.universal-robots.com/industries/automotive-manufacturing/glue-adhesive-application/)
inspired the layout, with the cover removed and the gear train in place.
`gearbox.glb` is an illustrative CAD assembly. Its bounds are 558 × 326 ×
201 mm including the feet and shafts, with the cover face 105 mm above
the base. The photo supplies no dimensions or vehicle identification.

[scripts/build_gearbox.py](../../scripts/build_gearbox.py) uses the
[bd_warehouse](https://github.com/gumyr/bd_warehouse) CAD library for
module 3 involute gears, 25 × 52 × 15 mm cylindrical roller bearings
and M10 socket head screws. The three pairs of gears have 72/28, 38/18
and 36/22 teeth, with centres spaced 150, 84 and 87 mm respectively.
The script models the casting, carrier, shafts and mounting hardware
and bakes ambient occlusion into the exported mesh.

`flange.js` stores two closed routes derived from the same outline as
the machined face, 8 mm and 5 mm out from the cavity. The 16 cover bolt
holes sit on an 18 mm offset. The smoke test samples the simulated bead
centre and both sides directly against the exported flange triangles.

## Rebuild

Run from the repository root with Python 3.12. Only the windshield
conversion needs an external input file, extracted from the Yaris archive.

```sh
pip install numpy shapely trimesh bd_warehouse==0.4.0 mapbox-earcut embreex pillow
python scripts/convert_workpieces.py Yaris/YarisD_V2g.key
python scripts/build_gearbox.py
node tests/dispensing-smoke.mjs
```

SHA-256 of the Yaris source file

| File | Digest |
| --- | --- |
| YarisD_V2g.key | `9eb0bda9a3299a6d07d2f19f8291e05cc7bb5b05d62c718897adc0ce9619f400` |
