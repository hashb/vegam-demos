#!/usr/bin/env bash
# Rebuild the WebAssembly modules in wasm/ from source.
#
#   scripts/build-wasm.sh [vegam checkout]
#
# Needs the Emscripten SDK on PATH (source emsdk_env.sh; built with 7.0.5) and
# git, cmake, curl.
#
# vegam.{js,wasm} is built from ext/ (vegam's bindings plus the extensions of
# the demos) against vegam at the revision pinned in ext/CMakeLists.txt
# (VEGAM_REVISION). Without an argument CMake fetches that revision from
# GitHub. While vegam is private, pass a local checkout of
# hashb/vegam-topp3-dev instead: the pinned revision is exported from it with
# `git archive`, whatever is checked out there.
#
# Set VAMP=0 to rebuild vegam only. VAMP_REF selects the VAMP revision.
set -euo pipefail

here="$(cd "$(dirname "$0")/.." && pwd)"
vamp_ref="${VAMP_REF:-7a5052da0565ac17825af217ea82978ad46b28f6}"
vegam_rev="$(sed -n 's/^set(VEGAM_REVISION \([0-9a-f]*\).*/\1/p' "$here/ext/CMakeLists.txt")"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

command -v emcmake >/dev/null || { echo "emcmake not found: source emsdk_env.sh first" >&2; exit 1; }

fetch=()
if [ $# -ge 1 ]; then
  git -C "$1" cat-file -e "$vegam_rev^{commit}" 2>/dev/null ||
    { echo "$1 does not have vegam $vegam_rev: git fetch it first" >&2; exit 1; }
  mkdir "$work/vegam-src"
  git -C "$1" archive "$vegam_rev" | tar -x -C "$work/vegam-src"
  fetch=(-DFETCHCONTENT_SOURCE_DIR_VEGAM="$work/vegam-src")
fi

# Eigen (headers only), with vegam's installer.
eigen_installer="$work/install_eigen.sh"
if [ $# -ge 1 ]; then
  cp "$work/vegam-src/tools/install_eigen.sh" "$eigen_installer"
else
  curl -fsSL "https://raw.githubusercontent.com/hashb/vegam-topp3-dev/$vegam_rev/tools/install_eigen.sh" -o "$eigen_installer"
fi
bash "$eigen_installer" "$work/eigen" 3.4.0

# vegam with the extensions.
emcmake cmake -S "$here/ext" -B "$work/ext" "${fetch[@]}" \
  -DEigen3_DIR="$work/eigen/share/eigen3/cmake"
cmake --build "$work/ext" --parallel
cp "$work/ext/wasm/vegam.js" "$work/ext/wasm/vegam.wasm" "$here/wasm/vegam/"

if [ "${VAMP:-1}" != 0 ]; then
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
  echo "vamp:  $vamp_ref"
fi

echo "vegam: $vegam_rev"
echo "ext:   $(git -C "$here" rev-parse HEAD) (plus any uncommitted changes in ext/)"
echo "Update wasm/README.md with these revisions."
