# WebAssembly modules

Built with `scripts/build-wasm.sh` (Emscripten 7.0.5). Checked in until vegam
has public releases. The vegam module is built from [`ext/`](../ext/) against
the vegam revision pinned there; rebuild it whenever `ext/` changes.

| Module | Source | Revision |
|---|---|---|
| `vegam/vegam.js`, `vegam/vegam.wasm` | [hashb/vegam-topp3-dev](https://github.com/hashb/vegam-topp3-dev) (private), unchanged, with its `bindings/wasm.cpp`, plus the extensions in [`ext/`](../ext/) (`module.cpp`, `robot_model.hpp`, `suction_grip.hpp`, `tool_frame.hpp`, `image_velocity.hpp`, `tray_friction.hpp`, `tool_deflection.hpp`, `process_wrench.hpp`, `shim.js`) | vegam `36bc5ae7728c882d0963b4cf40785308896b5e93`; `ext/` as committed with this module |
| `vamp/ur5_wasm.js`, `vamp/ur5_wasm.wasm` | [KavrakiLab/vamp](https://github.com/KavrakiLab/vamp) (Apache-2.0), its own WebAssembly bindings, UR5 only, built for web + worker + Node | `7a5052da0565ac17825af217ea82978ad46b28f6` |

Both are ES modules: `import createVegam from './vegam/vegam.js'`, then
`const vegam = await createVegam()`. The API of the vegam module is documented
in vegam's `docs/wasm.md` (including the experimental `solveWaypoints` binding), and the extensions (`RobotModel`,
`jointTorque`, `Camera`, `trayFriction`, `CutterCompliance`, ...) in [`ext/README.md`](../ext/README.md).
