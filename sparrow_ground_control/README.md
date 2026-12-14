# SPARROW Ground Control (Qt 6 / QML)

Laptop app for planning and, later, commanding the rover. Replaces the "phone web UI" of step 7.

**It only REQUESTS.** Plans, motion and stop are requests. Stop and safing live on the rover's Teensy (watchdogs, ELRS
failsafe, drive-inhibit latch); mux priority is stop > teleop > Nav2. The STOP REQUEST button is a convenience, never a
replacement for the hardware E-stop, and in standalone mode it reports "NOT SENT".

## Build and run
```
brew install qt cmake ninja                # Qt 6.5+; tested with 6.12.1
cmake -S sparrow_ground_control -B build-gc -G Ninja -DCMAKE_PREFIX_PATH=$(brew --prefix)
cmake --build build-gc
./build-gc/sparrow_ground_control --grid sparrow_ground_control/data/demo.spgrid
./build-gc/gc_tests                         # QCOMPARE suite; QT_QPA_PLATFORM=offscreen for headless
./build-gc/sparrow_ground_control --grid data/demo.spgrid --screenshot out.png   # headless self-test render
```
Terrain files are SPGRID01 (see `sparrow_traverse_core/include/sparrow_traverse/grid_file.hpp`). A synthetic one:
`sparrow_plan --make-demo-grid out.spgrid 128 5 7` (size, cell m, seed). Real maps come from step 10's preprocessing.

## What it does now
- Map with hillshade, pan/zoom, hover readout (x, y, elevation, slope), red shading where terrain exceeds the climb limit.
- Set the rover position, click multiple waypoints (drag to move, right-click to remove), paint keep-out rectangles.
- Plans start -> w1 -> w2 -> ... leg by leg with the real core planner on a worker thread (auto re-plan, debounced).
  Fastest or Safest, optional sunlight-only, start battery, climb-slope limit (25 vs 30 deg is still an open project
  question, so it is a parameter), sun clock offset.
- Per route and per leg: distance, travel time, max slope, planning time; battery at start/end/lowest; alerts for a
  rejected leg (with the planner's reason), battery under the floor, corners tighter than the turn radius.
- Elevation and projected-battery charts; hovering a chart moves a marker along the route on the map.
- Export / import plan JSON (`sparrow-route-1`, same format the planner emits). Import shows a plan without re-planning.

## Big maps
The terrain file is memory-mapped, never loaded whole. A box-averaged overview pyramid is built in the background and the
renderer picks the level that matches the zoom; zoomed-in views read only the visible window. Measured on this laptop
(Apple M-series, file in page cache) with an 8192 x 8192 grid (268 MB): open 0 ms, overviews 0.5 s, full-map render 24 ms,
zoomed render 35 ms. **Not measured:** the 40000 x 40000 LOLA maps (6.4 GB; building overviews reads every cell once, so
expect it to be disk-bound) and any GPU path (rendering is CPU, on a worker thread).
Planning runs on a window around the route (route bounding box + margin, capped at 1536 x 1536 cells; the cap is a
TBD placeholder to be set from Orin measurements). A route too large for the window is rejected with a message.

## Not done / not verified
- **No rover link.** `StandaloneLink` only. Telemetry (pose, battery), "Drive route" and a real stop request arrive with a
  ROS link implementing `IRoverLink` (rclcpp: Traverse action, stop-request topic, pose + battery subscriptions).
  That needs a ROS install, so it has to be built in the devcontainer.
- **Battery numbers are a placeholder model**, not measurements (330 Wh, 66 Wh floor, 60 W base load, ...).
- **Waypoint order is the order you click.** No reordering/optimisation yet.
- **Sunlight dithering** (see PROJECT_MEMORY.md) is unresolved: sunlight plans may be rejected as curvature violations.
- Shading at coarse zoom levels uses averaged heights, so its slope overlay is approximate.
- Telemetry plots, logging/replay, geofence editing and checklists are not built.

## Update: full GeoTIFF map, search replay, new UI

- **Whole map.** `tools/geotiff_to_spgrid.py` streams the 40000x40000 LOLA GeoTIFF (own zlib + float-predictor decoder, numpy + tifffile for tags only) into SPGRID01. `ldem` is already in metres. Run: `python tools/geotiff_to_spgrid.py geotiffs/ldem_87s_5mpp.tif geotiffs/ldem_87s_5mpp.spgrid`. The app memory-maps the 6.4 GB file and builds a box-averaged overview pyramid in the background (measured ~27 s with the file cached; cold-disk time not measured).
- **Planning window.** Route bounding box + margin; if over 1536x1536 cells (TBD placeholder cap) it is block-averaged by a power of 2. No-data cells are dilated by 2 and treated as keep-out.
- **Search replay.** The planner can record every expanded node (opt-in, zero cost when off). The map replays the search (purple to yellow by expansion order, white current branch) before each leg's final path is drawn.
- **Real-terrain finding (informational).** On 40 random 0.6-2 km legs near the pole: Fastest 17 ok; Safest almost all unreachable under the 16/12 deg limits on 5 m data. `smoothed_path_invalid` is genuine roughness.
- Stop request is NOT SENT in standalone mode (no ROS link yet). The 25 vs 30 deg slope requirement is still unresolved.

- **Map layers** (Display card): Relief (hillshade), Elevation (colour, auto-contrast over the 2nd-98th percentile of the view) and Slope (0-30 deg colour). The "Average Sun visibility" map is a different LOLA product that is not in `geotiffs/`; it is not derivable from `ldem` alone.
- **Charts:** elevation, battery used (cumulative Wh), power draw (W), projected battery. All battery/power numbers are the placeholder model.
- **Export:** `.json` = full route (legs, profiles, request); `.csv` = one row per profile sample (leg, x, y, distance, time, elevation, slope, battery, energy used, power) with the totals in `#` header lines.

- **NASA hillshade as the base relief.** `python tools/geotiff_to_spgrid.py --u8 geotiffs/ldem_87s_5mpp_hillshade.tif geotiffs/ldem_87s_5mpp_hillshade.spimg` (8 s). The app opens `<grid>_hillshade.spimg` automatically if it sits next to the grid, or use `--image`. Its alignment was checked against `ldem` (correlation 0.97 with a computed hillshade, 0.19 if flipped). Without it the app shades the DEM itself.
- **Contour lines** (Display card): auto interval, every 5th line stronger; use them to tell a hill from a hollow.
- `ldec_87s_5mpp.tif` is NOT used: it is a 5-class (0-4) 8-bit raster, 94% zeros with sparse speckle. Its meaning is not documented here, so it is not interpreted.
