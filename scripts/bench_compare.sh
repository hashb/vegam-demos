#!/usr/bin/env bash
# Build vegam, Ruckig Community and TOPPRA at pinned commits and run the Ruckig-style
# comparison in benchmarks/compare. Results go to build/compare/results/.
set -euo pipefail
cd "$(dirname "$0")/.."
work="$PWD/build/compare"
results="$work/results"
quick=${1:-}
export MPLCONFIGDIR="$work/matplotlib" MPLBACKEND=Agg
for tool in git cmake curl tar uv; do
  command -v "$tool" >/dev/null || { echo "Install $tool before running the comparison." >&2; exit 1; }
done

vegam_rev=7d4a5019f378b634882c69c156026c99800fba34
ruckig_rev=4b30fdc917360740092b6a07baa263876d9ba15d  # Ruckig Community 0.19.6
toppra_rev=7a7bbcaa1a47c324964d4f013a1e21642edc9eac  # TOPPRA 0.6.11 + exposed C++ parametrizers

# Export a pinned commit from a local clone if it has it, otherwise fetch just that commit.
export_source() {
  local repo=$1 remote=$2 rev=$3 dest=$4
  if [[ -f "$dest/.exported" ]]; then return; fi
  if ! git -C "$repo" cat-file -e "$rev^{commit}" 2>/dev/null; then
    repo="$work/src/$rev.git"
    git init --quiet --bare "$repo"
    git -C "$repo" fetch --depth=1 "$remote" "$rev"
  fi
  mkdir -p "$dest"
  git -C "$repo" archive "$rev" | tar -x -C "$dest"
  touch "$dest/.exported"
}
mkdir -p "$work/src" "$results"
export_source "${VEGAM_SOURCE_DIR:-../vegam-topp3-dev}" git@github.com:hashb/vegam-topp3-dev.git "$vegam_rev" "$work/src/vegam"
export_source "${RUCKIG_SOURCE_DIR:-../ruckig}" https://github.com/pantor/ruckig.git "$ruckig_rev" "$work/src/ruckig"
export_source "${TOPPRA_SOURCE_DIR:-../toppra}" https://github.com/hashb/toppra.git "$toppra_rev" "$work/src/toppra"

if [[ ! -x "$work/env/bin/python" ]]; then uv venv --python 3.12.13 "$work/env"; fi
export VIRTUAL_ENV="$work/env" PATH="$work/env/bin:$PATH"
uv pip install numpy==2.5.5 matplotlib==3.11.2 scipy==1.18.1 toppra==0.6.11
if [[ ! -d "$work/eigen" ]]; then
  bash "$work/src/vegam/tools/install_eigen.sh" "$work/eigen" 3.4.0 > "$work/eigen.log"
fi

cmake -S benchmarks/compare -B "$work/native" -GNinja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$work/eigen" -DVEGAM_SOURCE_DIR="$work/src/vegam" \
  -DRUCKIG_SOURCE_DIR="$work/src/ruckig" -DTOPPRA_SOURCE_DIR="$work/src/toppra"
cmake --build "$work/native"

state=(--problems 1000) waypoints=(--problems 50 --dofs 3,6,7)
if [[ "$quick" == quick ]]; then
  state=(--problems 50) waypoints=(--problems 3 --dofs 6 --counts 2,4,8,16)
fi
"$work/native/compare" state "${state[@]}" > "$results/state.csv"
"$work/native/compare" waypoints "${waypoints[@]}" --problems-out "$work/waypoint_problems.csv" \
  > "$results/waypoints_cpp.csv"
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python -I benchmarks/compare/toppra_python.py \
  "$work/waypoint_problems.csv" > "$results/waypoints_python.csv"
python -I benchmarks/compare/report.py "$results" --machine "${BENCH_MACHINE:-$(uname -m)}"
echo "Comparison results: $results"
