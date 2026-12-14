# SPARROW Traverse Planner - Project Memory

Living notes so any session (or person) can pick up where we left off. Update this file at the end of every step.
Not a substitute for the README (user-facing) - this is decisions, assumptions, and status.

## Context
- SPARROW: 1/10-scale CSA rover testbed (York ENG 4000 Team 35). Jetson Orin Nano Super, JetPack 6, ROS 2 Humble + Nav2, Teensy 4.1 micro-ROS.
- Humble EOL May 2027: keep ROS code free of Humble-only APIs so it ports to Jazzy.
- This repo: traverse planner. Raw LOLA GeoTIFFs live in `geotiffs/` (untracked, ~8.7 GB; never commit).
- Source docs: `Sparrow-20261213T020538Z-1-001.zip` (ConOps, trade studies, minutes). Untracked.

## Settled design (do NOT change without asking the user)
- Global planner: Space-Time A*, header-only C++17 `space_time_astar.hpp`; State/Node/IEnvironment; verified against MockEnvironment. Deterministic only (no sampling/neural).
- Elevation is a cost attribute; search space is 2D + time. Wait = move that advances t in place.
- Shadows = time-varying hard obstacles. Battery = HARD floor (infeasible move), never a cost term.
- Slope limits HARD (blocked edges). All limits are config params. Defaults: Fastest 25 deg; Safest 16 deg along-track, 12 deg cross. 25 vs 30 deg is unresolved project-wide: keep as a parameter, say so in README.
- Stop/safing stay on the Teensy (watchdogs, ELRS failsafe, drive-inhibit latch). Nav2/phone UI only REQUEST motion; never a software-only stop. Mux priority: stop > teleop > Nav2.
- RTK/GNSS = ground-truth logging only. Localization = wheel odom + IMU EKF. REP-105 frames. Goals = local ENU metres in map frame.
- Compute budget TBD: report expanded nodes + planning time; bound memory; avoid per-plan heap churn.
- No GDAL/rasterio in any package that runs on the rover (preprocessing is offline Python only).

## Cost model (implemented exactly; all numbers are TBD placeholders in `config.hpp`)
- 16-connected (8 neighbours + 8 knight moves). Reject blocked corner cuts; knight: check 2 intermediate cells, max slope over end+mid samples.
- Edge blocked if max|s| > climb, or cross-slope > cross limit, or keep-out touched.
- v(s): uphill v0*max(0.3, 1-0.6 s/25); downhill v0*(1+0.1*min(1,|s|/25)); v0 = 3 m/s demo scale.
- cost = t*(1+k q^2), q = max(|s|, cross, hw*hazard[b])/25deg; Fastest k=0; Safest k=4, hw=0.7. hazard = max slope within 2 cells.
- h = Euclid/(1.1 v0): admissible + consistent; test A* == Dijkstra.
- Sunlight: nK=36 lit masks, 360 slots x 3 s. Lit = faces sun and 1-cell ray march (bilinear) unblocked. Occupy only if lit at arrival slot; wait only if lit at next slot. Move slots = max(1, round(t/3)).
- Battery: SoC Wh, drain(speed, slope), solar gain only when lit, hard floor; swappable `IBatteryModel`; placeholders marked "TBD - placeholder, not a measurement".

## Assumptions I made (flag to user; change on request)
1. Search key is (x,y,t); battery is a per-node label with Pareto dominance on (g, battery). Reconciles "State (x,y,t)/Node(g,battery)" with "State is (x,y,t,battery)".
2. Fastest cross-slope limit was not specified -> defaulted to 25 deg (TBD).
3. Wait cost = one slot of time (3 s), no slope penalty (rover is stationary).
4. `len` in t = len/v and in s = atan(dz/len) is the HORIZONTAL edge length.
5. q uses max |s| over end+mid samples (same value used for the limit check).
6. Start cell need not be lit; only arrivals are checked. Waiting requires lit at next slot.
7. Sun is checked only at arrival slot, not during transit of multi-slot moves (limitation).
8. Static mode (sunlight off): t is collapsed out of the search key; no waits; battery drains without solar gain.
9. Slot rounding: a move takes >= 1 slot (3 s) even if its physical time is shorter, so the sun clock can run faster than cost-time at demo scale. Worth reviewing.
10. cmake/ninja installed via pip into a scratch venv on this Mac (no brew cmake, no Docker here).

## Requirement traceability used
MR-233 climb slope, MR-231 tip-over/cross-slope, MR-241 speed range, MR-251 endurance, MR-521 replan <= 2 s, MR-551 geofence, MR-552 obstacle stop distance, MR-533 simulation parity, MR-511..513 swappable planner plugins. Anything else: "TBD requirement".

## Step status
| # | Step | Status |
|---|------|--------|
| 1 | sparrow_traverse_core + GoogleTest | DONE: 37 tests pass (17 s Release; also clean under ASan+UBSan) |
| 2 | Benchmark | DONE: bench/RESULTS.md (laptop only; Orin section marked NOT MEASURED) |
| 3 | Smoothing + curvature check (> 1/m) | DONE: path_smoothing.hpp, 7 tests, `sparrow_curvature_report` |
| 4 | Dockerfile + devcontainer | WRITTEN, NOT BUILT (no Docker on this Mac). devcontainer.json parses as JSON. Core itself builds+tests on arm64 macOS (Apple clang), not yet on Linux aarch64/gcc. |
| 5 | sparrow_traverse_ros Nav2 plugin | DECISION: user chose REPLACE Smac. Logic in core `traverse_planner.hpp` (57 tests pass). ROS package written but NOT BUILT (no ROS on this Mac). |
| 6 | TraverseGoal msg/action | DONE in core (traverse_goal.hpp: validate + JSON + toRequest; 7 tests, suite 64 pass). ROS msg/TraverseGoal.msg + action/Traverse.action written, NOT BUILT. No action SERVER node yet (needs rclcpp_action; ask before adding). |
| 7 | Ground-control app (CHANGED by user: laptop app, Qt 6/QML + C++ instead of phone web UI) | DONE for map/waypoints/planning/stats/battery/charts/stop-request/import-export: `sparrow_ground_control/` (18 QtTest pass, also under ASan; screenshot self-test looked at). Core gained route_planner.hpp + sparrow_plan CLI (suite 71 pass). NO rover link yet (StandaloneLink); stop button reports NOT SENT. Qt installed via brew. 8192^2 map scale check measured; 40000^2 not. |
| 8 | Gazebo world + launch | todo (may not be finishable here) |
| 9 | tc netem link-delay test | todo (tc is Linux-only) |
| 10 | Python GeoTIFF preprocessing | todo |

## Environment notes
- Scratch venv with cmake/ninja/python libs: `/private/tmp/claude-501/s/637841903285/scratchpad/v` (may be cleared).
- Rules: ask before adding unlisted deps; never claim a step works without running it; mark estimates; commit after each step.

## Findings from step 1 (tell the user)
- **Sunlight + battery is very expensive.** Exact (g, battery) Pareto labels explode; sunlight alone is ~50 ms for 10 plans on 48x48, sunlight+battery was ~56 s (about 1000x). Most of the cost is goals with NO route: the search exhausts every (x,y,t) key and label (hit a 2M-expansion cap in a probe). Mitigations: `SearchOptions::battery_eps` (static+battery: 12,678 -> 2,679 expansions, identical costs; no help for sun+battery no-route), an expansion cap, and a cheap 2D reachability/goal-lit pre-check before the time-expanded search (do this in step 5 goal validation). Not yet decided with the user.
- Under the default synthetic terrain a 60 m ridge shadows most of the map at 5 deg sun elevation; sunlight tests use ridge-free terrain (`makeSunTerrain`).
- With default placeholders the planner never chose to wait in the tests (waits=0): waiting costs time and the 40 W solar gain < 60 W base load, so waiting never recovers charge.
- Build/test commands: `cmake -S sparrow_traverse_core -B <build> -G Ninja && cmake --build <build> && <build>/sparrow_core_tests` (cmake/ninja come from the scratch venv; GoogleTest v1.14.0 via FetchContent).

## Findings from steps 2-3 (tell the user)
- Laptop (M1) benchmark: static 3.5 ms (96^2) / 33 ms (256^2); sunlight 74 ms / **1.94 s median, 3.6 s max** (MR-521 budget is 2 s: at risk on the Orin); exact battery labels hit the cap at 256^2; `battery_eps=0.05` fixes static+battery but only partly sunlight+battery. Failing/infeasible plans dominate cost.
- Curvature: fillet smoothing at r_min = 1 m. Violations appear only when large turns sit on short legs. Slalom layout: 0 violations at 5 m cells, 10 violations (max 4/m) at 0.5 m cells. => if the 1:10 horizontal rescale is used (0.5 m cells) the planner needs a curvature-aware step, not just reporting.
- Smoothing + sub-cell bilinear heights can exceed the planner's edge-slope check: on the 96x96 demo terrain at 5 m cells, 44 smoothed samples were > 25 deg (max 30.1). Planner checks centre-to-centre slopes only. Options (undecided): plan with a margin below the limit, or re-validate and reject.

## Step 5 (replace Smac) notes
- Decision (user): replace Smac Hybrid-A*. Plugin returns our smoothed path; reject (throw) with a reason if it is not drivable.
- Core additions: grid_file.hpp (SPGRID01 format), traverse_planner.hpp (validation + diagnosis + strict smoothed re-check + curvature policy), Polygon geofence, sun slot offset, live battery state.
- BUG FOUND+FIXED: a 180 deg reversal made the fillet tangent unbounded and smoothPath looped ~forever. Now clamped and reported as a violation (regression test).
- FINDING (needs user decision): with sunlight on, optimal paths dither/cusp to dodge shadows because a move costs ~1.7 s but advances the sun clock a full 3 s slot, which is cheaper than waiting 3 s. Default policy rejects them (curvature_violation). Options: wait cost below move cost, charge max(t, slots*slot_s) per move, or a no-reversal rule. Do NOT change the cost model without asking.
- Install/export of the core verified with a find_package consumer (EXPORT_NAME core => sparrow_traverse::core).
- Not yet done in the plugin: runtime keep-out brush updates from the UI (step 7) and the TraverseGoal message (step 6).

## Step 7 notes
- User switched step 7 from phone web UI to a laptop all-in-one app and chose Qt 6/QML (installed via Homebrew, ~all Qt modules).
- Stop button = REQUEST only; real stop stays on the Teensy. Browser prototype was deleted (never run in a browser).
- Qt's `slots` keyword macro collided with a variable in core; renamed to `nslots`.
- Bug found: MapViewItem must wait for its in-flight render before the mapped terrain is freed (fixed, test passes under ASan).

## Step 7 update (full map, replay, UI)
- Converter `tools/geotiff_to_spgrid.py` (partial step 10; uses tifffile, not rasterio; no synthetic-GeoTIFF test yet).
- Search trace in core (`SearchTrace`), replay in Qt app, planning-window decimation, no-data keep-out.
- Open: sunlight dithering decision (charge max(t, slots*3 s) per move recommended); steps 8-10; ROS link.
