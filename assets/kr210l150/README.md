# KUKA KR 210 L150

The seven GLB files are conversions of the
[ROS-Industrial visual meshes](https://github.com/ros-industrial/kuka_experimental/tree/8d9292b04a22628b1b78d989e2ddd3abb913bf92/kuka_kr210_support/meshes/kr210l150/visual).
The source package credits Shaun Edwards and lists BSD in its
[manifest](https://github.com/ros-industrial/kuka_experimental/blob/8d9292b04a22628b1b78d989e2ddd3abb913bf92/kuka_kr210_support/package.xml).
The upstream repository's Apache 2.0 [LICENSE](LICENSE) is included here.

The [original Xacro](https://github.com/ros-industrial/kuka_experimental/blob/8d9292b04a22628b1b78d989e2ddd3abb913bf92/kuka_kr210_support/urdf/kr210l150_macro.xacro)
supplies the visual origins, joint axes, offsets, position and velocity
limits and flange frame. See [kuka.js](../../adhesive-dispensing/kuka.js).
The dispenser and its hose are separate demo geometry.

To regenerate the files from the seven DAE files in the visual folder, run
the following commands from the repository root in a Python environment.

```sh
pip install trimesh pillow pycollada scipy
python scripts/convert_assets.py kr210l150 /path/to/visual assets/kr210l150
```

Conversion applies the inch-to-metre scale and visual rotations, merges
primitives by color, removes duplicate and degenerate faces, smooths normals
and converts the diffuse colors to glTF materials.
