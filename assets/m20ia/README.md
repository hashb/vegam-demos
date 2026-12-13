# FANUC M-20iA

The seven GLB files are conversions of the
[ROS-Industrial visual meshes](https://github.com/ros-industrial/fanuc/tree/d8f42bd73584b255df87098395512538882caea1/fanuc_m20ia_support/meshes/m20ia/visual)
(BSD, TU Delft Robotics Institute; [LICENSE](LICENSE)).

The [original Xacro](https://github.com/ros-industrial/fanuc/blob/d8f42bd73584b255df87098395512538882caea1/fanuc_m20ia_support/urdf/m20ia_macro.xacro)
supplies the joint origins, axes, position and velocity limits and the
`tool0` frame. See [robot.js](../../arc-welding/robot.js). The torch, riser
and acceleration and jerk limits are demo values.

To regenerate the files from the STL files in the visual folder:

```sh
pip install trimesh scipy
python scripts/convert_assets.py m20ia /path/to/visual assets/m20ia
```

The STL files have no colors. The conversion paints the links FANUC yellow
and the flange dark, and smooths normals below 30°.
