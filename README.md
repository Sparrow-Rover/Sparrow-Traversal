# Sparrow-Traversal

The traversal algorithm that lets the SPARROW lunar rover (York ENG 4000, Team 35) drive to a given point, plus a laptop
ground-control app to plan routes with it.

| Folder | What it is |
|---|---|
| `sparrow_traverse_core/` | Header-only C++17 planner (space-time A*, slope/shadow/battery constraints, smoothing). No dependencies; its tests download GoogleTest automatically at configure time (needs internet and git once). |
| `sparrow_ground_control/` | Qt 6 / QML laptop app: map, waypoints, route planning, search replay, charts, export. |
| `sparrow_traverse_ros/` | ROS 2 / Nav2 planner plugin (written, not built on a ROS machine yet). |
| `tools/` | Offline GeoTIFF to app-format converter (Python). |
| `scripts/setup.sh` | One-command setup for the app. |

## Quick start (macOS or Debian/Ubuntu)

```bash
git clone <this repo> && cd Sparrow-Traversal
scripts/setup.sh            # installs cmake, ninja, Qt 6 (Homebrew/apt), a Python venv, builds the app, runs the tests
build-gc/sparrow_ground_control --grid sparrow_ground_control/data/demo.spgrid   # tiny built-in demo map
```

`scripts/setup.sh --dry-run` prints what it would do without changing anything. `--no-tests` skips the test run.
`--convert` also converts the GeoTIFFs (next section). It is safe to re-run and never deletes anything.

Requirements it installs: **CMake >= 3.21, Ninja, a C++17 compiler, Qt >= 6.5** (Quick, QuickControls2, QuickDialogs2,
Shapes, Concurrent, Test) and, only for the map converter, **Python 3 with numpy and tifffile**
(`tools/requirements.txt`). On macOS, Homebrew is needed first (<https://brew.sh>).

### Manual build (if you do not want the script)

```bash
brew install cmake ninja qt        # Linux: see the package list in scripts/setup.sh
cd Sparrow-Traversal               # always run cmake from the repo root
cmake -S sparrow_ground_control -B build-gc -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$(brew --prefix qt)"
cmake --build build-gc
```

## Get the map data (the real Moon map)

The GeoTIFFs are **not in the repo** (several GB). Put these LOLA south-pole 5 m/pixel files in `geotiffs/`:

* `ldem_87s_5mpp.tif`: elevation (40000 x 40000, 200 km, values already in metres). **Required.**
* `ldem_87s_5mpp_hillshade.tif`: NASA shaded relief, makes the map much clearer. Optional.
* `ldsm_87s_5mpp.tif` (slope) and `ldec_87s_5mpp.tif` are **not used** by the app.

Then convert them once (about 30 s and 8 s; needs the Python venv that `setup.sh` creates):

```bash
.venv/bin/python tools/geotiff_to_spgrid.py geotiffs/ldem_87s_5mpp.tif geotiffs/ldem_87s_5mpp.spgrid                 # 6.4 GB
.venv/bin/python tools/geotiff_to_spgrid.py --u8 geotiffs/ldem_87s_5mpp_hillshade.tif geotiffs/ldem_87s_5mpp_hillshade.spimg   # 1.6 GB
build-gc/sparrow_ground_control          # opens geotiffs/ldem_87s_5mpp.spgrid by default when it exists
```

Without the `.spgrid` the app only has the 640 m demo map, which looks blocky because it is tiny.

## Using the app

1. **Rover** tool: click the map to place the rover (green triangle). **Waypoints** tool: click destinations.
2. Choose **Fastest** or **Safest**, and the **Visiting order** (*As placed* or *Fastest order*, which reorders the points).
3. Press **Plan route**. Nothing plans while you place points. Watch the search replay, then the route and its charts appear.
4. **Export** writes a readable **PDF report** (verdict, map, leg table, charts, caveats), a spreadsheet-friendly `.csv`, or the full route as `.json`.
5. The **STOP REQUEST** button is only a request. Real stop and safing live on the rover's Teensy and hardware E-stop. In
   standalone mode it reports "NOT SENT".

Map layers (Relief / Elevation / Slope), contour lines and the steep-slope tint are in the **Display** card.
Long routes are planned on a coarser grid automatically; the search memory limit is automatic (half of RAM) and can be set
under **Constraints**.

## Tests

```bash
QT_QPA_PLATFORM=offscreen build-gc/gc_tests                                   # app: 27 tests
cmake -S sparrow_traverse_core -B build-core -G Ninja && cmake --build build-core && ctest --test-dir build-core   # core: 75 tests
```

## Honest status and open items

* All battery numbers are a **placeholder model** (330 Wh), not measurements. Marked "TBD" in the code.
* The 25 vs 30 degree slope requirement is unresolved, so it is a parameter (Fastest 25, Safest 16 along / 12 cross).
* Not built or tested here: the ROS 2 / Nav2 plugin, the Docker image, Gazebo and the link-delay test (steps 8-10 of the plan).
* There is no rover link yet; the app only plans.
* Details for each part: `sparrow_ground_control/README.md`, `PROJECT_MEMORY.md`.
