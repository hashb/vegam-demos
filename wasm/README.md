# WebAssembly modules

Built with `scripts/build-wasm.sh` (Emscripten 7.0.5). Checked in until vegam
has public releases.

| Module | Source | Revision |
|---|---|---|
| `vegam/vegam.js`, `vegam/vegam.wasm` | [hashb/vegam-topp3-dev](https://github.com/hashb/vegam-topp3-dev) (private), `bindings/wasm.cpp` from [PR #85](https://github.com/hashb/vegam-topp3-dev/pull/85) | `9473b718a62470b62e17f4543cdce058289cbcca` |
| `vamp/ur5_wasm.js`, `vamp/ur5_wasm.wasm` | [KavrakiLab/vamp](https://github.com/KavrakiLab/vamp) (Apache-2.0), its own WebAssembly bindings, UR5 only, built for web + worker + Node | `7a5052da0565ac17825af217ea82978ad46b28f6` |

Both are ES modules: `import createVegam from './vegam/vegam.js'`, then
`const vegam = await createVegam()`. The API of the vegam module is documented
in vegam's `docs/wasm.md`.
