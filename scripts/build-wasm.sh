#!/usr/bin/env bash
# Rebuild the WebAssembly modules in wasm/ from source.
#
#   scripts/build-wasm.sh <vegam checkout> [vamp ref]
#
# Needs the Emscripten SDK on PATH (source emsdk_env.sh; built with 7.0.5) and
# git, cmake, curl. vegam is private for now, so pass a local checkout of
# hashb/vegam-topp3-dev (with the WebAssembly build, PR #85 or later).
set -euo pipefail

vegam_src="$(cd "${1:?usage: $0 <vegam checkout> [vamp ref]}" && pwd)"
vamp_ref="${2:-7a5052da0565ac17825af217ea82978ad46b28f6}"
here="$(cd "$(dirname "$0")/.." && pwd)"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

command -v emcmake >/dev/null || { echo "emcmake not found: source emsdk_env.sh first" >&2; exit 1; }

# Eigen (headers only).
"$vegam_src/tools/install_eigen.sh" "$work/eigen" 3.4.0

# vegam.
emcmake cmake -S "$vegam_src" -B "$work/vegam" -DVEGAM_BUILD_WASM=ON \
  -DEigen3_DIR="$work/eigen/share/eigen3/cmake" \
  -DVEGAM_BUILD_TESTS=OFF -DVEGAM_BUILD_EXAMPLES=OFF -DVEGAM_INSTALL=OFF
cmake --build "$work/vegam" --parallel
cp "$work/vegam/wasm/vegam.js" "$work/vegam/wasm/vegam.wasm" "$here/wasm/vegam/"

# VAMP, UR5 module only. VAMP's WebAssembly build targets the main thread;
# the demo plans in a web worker, so the environment list gains "worker".
git clone --quiet https://github.com/KavrakiLab/vamp.git "$work/vamp-src"
git -C "$work/vamp-src" checkout --quiet "$vamp_ref"
sed -i.bak 's/"-sENVIRONMENT=web"/"-sENVIRONMENT=web,worker,node"/' "$work/vamp-src/cmake/EmscriptenBuild.cmake"
emcmake cmake -S "$work/vamp-src" -B "$work/vamp" -DVAMP_BUILD_WASM=ON \
  -DVAMP_BUILD_PYTHON_BINDINGS=OFF -DVAMP_INSTALL_CPP_LIBRARY=OFF \
  -DVAMP_WASM_ROBOT_MODULES=ur5 -DVAMP_WASM_ROBOT_STRUCTS=UR5
cmake --build "$work/vamp" --parallel
cp "$work/vamp/wasm/ur5_wasm.js" "$work/vamp/wasm/ur5_wasm.wasm" "$here/wasm/vamp/"

echo "vegam: $(git -C "$vegam_src" rev-parse HEAD)"
echo "vamp:  $vamp_ref"
echo "Update wasm/README.md with these revisions."
