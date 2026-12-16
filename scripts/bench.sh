#!/usr/bin/env bash
# Rebuild the recorded benchmark workloads without modifying source checkouts.
set -euo pipefail
cd "$(dirname "$0")/.."
mode=${1:-all}
case "$mode" in
  all|quick|ur5e|plots) ;;
  *) echo "Usage: bash scripts/bench.sh [all|quick|ur5e|plots]" >&2; exit 2 ;;
esac
work="$PWD/build/bench"
results="$work/results"
export MPLCONFIGDIR="$work/matplotlib" MPLBACKEND=Agg
studies=(solver_scaling waypoint_quality grid_convergence path_blending scene_retiming)

require() {
  command -v "$1" >/dev/null || { echo "Install $1 before running the benchmarks." >&2; exit 1; }
}

require uv
if [[ ! -x "$work/env/bin/python" ]]; then uv venv --python 3.12.13 "$work/env"; fi
export VIRTUAL_ENV="$work/env"
export PATH="$VIRTUAL_ENV/bin:$PATH"
uv pip install numpy==2.5.5 matplotlib==3.11.2

if [[ "$mode" == plots ]]; then
  results="$work/plots"
  mkdir -p "$results/ur5e"
  cp benchmarks/ur5e/results/m4-max/{summary,scaling}.csv "$results/ur5e/"
  python benchmarks/ur5e/report.py "$results/ur5e"
  for study in "${studies[@]}"; do
    mkdir -p "$results/$study"
    cp "benchmarks/results/m4-max/$study/summary.csv" "$results/$study/"
    python benchmarks/run_study.py "$study" --directory "$results/$study" --plot-only
  done
  echo "Benchmark plots: $results"
  exit 0
fi

for tool in git cmake curl tar; do require "$tool"; done
mkdir -p "$work/src"
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-4}
export CMAKE_PREFIX_PATH="$work/eigen${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"

# Use local Git objects when available, otherwise fetch just the pinned commit.
# Export into a separate tree so neither the build nor checkout touches user files.
export_source() {
  local repo=$1 remote=$2 rev=$3 dest=$4
  if [[ -f "$dest/.exported" ]]; then return; fi
  if ! git -C "$repo" cat-file -e "$rev^{commit}" 2>/dev/null; then
    repo="$work/src/$rev.git"
    git init --quiet --bare "$repo"
    if ! git -C "$repo" fetch --depth=1 "$remote" "$rev"; then
      echo "Could not fetch $rev from $remote. Check repository access or provide a local checkout containing this commit." >&2
      exit 1
    fi
  fi
  mkdir -p "$dest"
  git -C "$repo" archive "$rev" | tar -x -C "$dest"
  touch "$dest/.exported"
}

vegam_rev=0e7512c33421f58bdf36c08d92b256c519868ff5
stock_rev=7a7bbcaa1a47c324964d4f013a1e21642edc9eac
patched_rev=125d6fcca23a46d68b2a3cbb16f407325c8a5f38
vamp_rev=7a5052da0565ac17825af217ea82978ad46b28f6
vegam="$work/src/$vegam_rev"
stock="$work/src/$stock_rev"
patched="$work/src/$patched_rev"
export_source "${VEGAM_SOURCE_DIR:-../vegam-topp3-dev}" git@github.com:hashb/vegam-topp3-dev.git "$vegam_rev" "$vegam"
export_source "${TOPPRA_SOURCE_DIR:-../toppra}" https://github.com/hashb/toppra.git "$stock_rev" "$stock"
export_source "${TOPPRA_SOURCE_DIR:-../toppra}" https://github.com/hashb/toppra.git "$patched_rev" "$patched"

uv pip install scipy==1.18.1 Cython==3.3.2 \
  setuptools==84.2.1 wheel==0.48.0 pybind11==3.0.1 nanobind==3.1.0 \
  scikit-build-core==0.12.2 ninja==1.13.2 pytest
bash "$vegam/tools/install_eigen.sh" "$work/eigen" 3.4.0 > "$work/eigen.log" || {
  tail -20 "$work/eigen.log" >&2
  exit 1
}
uv pip install --no-build-isolation -e "$stock/python"
uv pip install --no-build-isolation "$vegam" -Ccmake.build-type=Release -Ccmake.define.CMAKE_CXX_STANDARD=17

build_variant() {
  cmake -S benchmarks/ur5e -B "$work/$1" -GNinja -DCMAKE_BUILD_TYPE=Release \
    -DTOPPRA_SOURCE_DIR="$2" -DPython_EXECUTABLE="$VIRTUAL_ENV/bin/python" \
    -Dpybind11_DIR="$(python -m pybind11 --cmakedir)"
  cmake --build "$work/$1"
}
build_variant stock "$stock"
build_variant patched "$patched"

fetch_resource() {
  local file=$1 blob=$2
  curl -fsSL --retry 3 "https://raw.githubusercontent.com/KavrakiLab/vamp/$vamp_rev/resources/$file" \
    -o "$resources/$file"
  if [[ "$(git hash-object "$resources/$file")" != "$blob" ]]; then
    echo "Unexpected contents for VAMP resource $file" >&2
    exit 1
  fi
}

if [[ "$mode" != ur5e ]]; then
  cmake -S benchmarks -B "$work/native" -GNinja -DCMAKE_BUILD_TYPE=Release -DVEGAM_SOURCE_DIR="$vegam"
  cmake --build "$work/native"
  uv pip install fire==0.7.1 tqdm==4.70.2 pyyaml==6.0.5 typing-extensions==4.16.0
  uv pip install --no-build-isolation vamp-planner==0.6.4 \
    -C 'cmake.define.VAMP_ROBOT_MODULES=ur5;panda' -C 'cmake.define.VAMP_ROBOT_STRUCTS=UR5;Panda'
  resources="$work/src/$vamp_rev/resources"
  if [[ ! -s "$resources/ur5/problems.json" ]]; then
    mkdir -p "$resources/ur5"
    fetch_resource problem_tar_to_pkl_json.py 5cc080ab27f8f96216f982dc643edc2c2f23c389
    fetch_resource ur5/problems.tar.bz2 2d2600d8cf31da0f97b4d58cefec571492289846
    python "$resources/problem_tar_to_pkl_json.py" --robot ur5
  fi
fi

# Keep the smoke run separate so it never replaces the full set of results.
set --
if [[ "$mode" == quick ]]; then
  results="$work/quick"
  set -- --warmups 0 --reps 1 --grid-points 41 81
fi
python benchmarks/ur5e/run.py --stock "$work/stock" --optimized "$work/patched" \
  --directory "$results/ur5e" "$@"

if [[ "$mode" != ur5e ]]; then
  for study in "${studies[@]}"; do
    set -- --directory "$results/$study"
    case "$study" in
      solver_scaling|waypoint_quality) set -- "$@" --bin-dir "$work/native" ;;
      scene_retiming) set -- "$@" --vamp-resources "$resources" ;;
    esac
    if [[ "$mode" == quick ]]; then
      set -- "$@" --warmups 0 --reps 1
      case "$study" in
        grid_convergence|scene_retiming) set -- "$@" --problems 2 ;;
        path_blending) set -- "$@" --paths 1 ;;
      esac
    fi
    echo "Running $study"
    python benchmarks/run_study.py "$study" "$@"
  done
fi
echo "Benchmark reports: $results"
