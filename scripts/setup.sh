#!/usr/bin/env bash
# One-shot setup for the Sparrow ground-control app on macOS (Homebrew) or Debian/Ubuntu.
#   scripts/setup.sh              install dependencies, build the app and run its tests
#   scripts/setup.sh --dry-run    print what it would do, change nothing
#   scripts/setup.sh --no-tests   skip the test run
#   scripts/setup.sh --convert    also convert the GeoTIFFs in geotiffs/ (needs the .tif files; see README)
# Safe to re-run. It never deletes anything.
set -euo pipefail

DRY=0; TESTS=1; CONVERT=0
for a in "$@"; do
  case "$a" in
    --dry-run) DRY=1 ;; --no-tests) TESTS=0 ;; --convert) CONVERT=1 ;;
    -h|--help) sed -n '2,8p' "$0"; exit 0 ;;
    *) echo "unknown option: $a" >&2; exit 2 ;;
  esac
done

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
run() { echo "+ $*"; if [ "$DRY" = 0 ]; then "$@"; fi; }

echo "== Sparrow setup in $ROOT"

# ---- 1. build tools + Qt 6 ---------------------------------------------------------------------------------------
case "$(uname -s)" in
  Darwin)
    if ! command -v brew >/dev/null 2>&1; then
      echo "Homebrew is required: https://brew.sh   (install it, then re-run this script)" >&2; exit 1
    fi
    command -v python3 >/dev/null 2>&1 || run brew install python
    for pkg in cmake ninja qt; do
      if brew list --formula "$pkg" >/dev/null 2>&1; then echo "ok: $pkg already installed"; else run brew install "$pkg"; fi
    done
    QT_PREFIX="$(brew --prefix qt 2>/dev/null || true)"
    ;;
  Linux)
    if command -v apt-get >/dev/null 2>&1; then
      run sudo apt-get update
      run sudo apt-get install -y build-essential cmake ninja-build python3 python3-venv \
        qt6-base-dev qt6-declarative-dev qt6-declarative-dev-tools qt6-shapes-dev qml6-module-qtquick \
        qml6-module-qtquick-controls qml6-module-qtquick-dialogs qml6-module-qtquick-layouts qml6-module-qtquick-shapes \
        qml6-module-qtquick-templates qml6-module-qtquick-window qml6-module-qtqml-workerscript libgl1-mesa-dev
    else
      echo "Unsupported Linux distro: install cmake, ninja, a C++17 compiler and Qt >= 6.5 (Quick, QuickControls2, QuickDialogs2, Shapes, Concurrent, Test) yourself." >&2; exit 1
    fi
    QT_PREFIX=""
    ;;
  *) echo "Unsupported OS: $(uname -s). Use macOS or Debian/Ubuntu." >&2; exit 1 ;;
esac

# ---- 2. Python venv for the GeoTIFF converter (not needed to run the app) ----------------------------------------------
if [ ! -d .venv ]; then run python3 -m venv .venv; fi
run .venv/bin/python -m pip install --quiet --upgrade pip
run .venv/bin/python -m pip install --quiet -r tools/requirements.txt

# ---- 3. build the app ---------------------------------------------------------------------------------------------
CMAKE_ARGS=(-S sparrow_ground_control -B build-gc -G Ninja -DCMAKE_BUILD_TYPE=Release)
if [ -n "${QT_PREFIX:-}" ]; then CMAKE_ARGS+=(-DCMAKE_PREFIX_PATH="$QT_PREFIX"); fi
run cmake "${CMAKE_ARGS[@]}"
run cmake --build build-gc

# ---- 4. tests -----------------------------------------------------------------------------------------------------
if [ "$TESTS" = 1 ]; then
  run env QT_QPA_PLATFORM=offscreen build-gc/gc_tests
  run cmake -S sparrow_traverse_core -B build-core -G Ninja -DCMAKE_BUILD_TYPE=Release
  run cmake --build build-core
  run ctest --test-dir build-core --output-on-failure
fi

# ---- 5. optional: convert the downloaded GeoTIFFs --------------------------------------------------------------------
if [ "$CONVERT" = 1 ]; then
  if [ -f geotiffs/ldem_87s_5mpp.tif ]; then
    run .venv/bin/python tools/geotiff_to_spgrid.py geotiffs/ldem_87s_5mpp.tif geotiffs/ldem_87s_5mpp.spgrid
  else echo "skip: geotiffs/ldem_87s_5mpp.tif not found (see README, 'Get the map data')"; fi
  if [ -f geotiffs/ldem_87s_5mpp_hillshade.tif ]; then
    run .venv/bin/python tools/geotiff_to_spgrid.py --u8 geotiffs/ldem_87s_5mpp_hillshade.tif geotiffs/ldem_87s_5mpp_hillshade.spimg
  else echo "skip: hillshade GeoTIFF not found (optional)"; fi
fi

echo
echo "== Done. Start the app with:"
echo "   build-gc/sparrow_ground_control                       # uses geotiffs/ldem_87s_5mpp.spgrid if present, else pass --grid"
echo "   build-gc/sparrow_ground_control --grid sparrow_ground_control/data/demo.spgrid   # tiny built-in demo map"
