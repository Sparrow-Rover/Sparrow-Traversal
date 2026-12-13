# sparrow_traverse_ros

Nav2 `nav2_core::GlobalPlanner` plugin wrapping `sparrow_traverse_core`. **It replaces Smac Hybrid-A*** as the
global planner; the Nav2 controller follows the smoothed path it returns.

> **Status: written, NOT BUILT.** The authoring machine is macOS with no ROS. Build and test it in the devcontainer:
> `colcon build --packages-up-to sparrow_traverse_ros --cmake-args -DSPARROW_BUILD_TESTS=OFF -DSPARROW_BUILD_BENCH=OFF`.
> The planning logic is unit tested in `sparrow_traverse_core` (not here), so this package is a thin adapter.

## What it does
`createPlan(start, goal)` -> bounds, geofence, keep-out, cheap 2D reachability pre-check, (sunlight) goal-ever-lit,
space-time A*, diagnosis of failures, fillet smoothing, **strict re-validation of the smoothed path** (keep-out +
slope limit, with margin re-plans), then a curvature check against `r_min_m`. Rejections throw with a reason
(`reject=goal_unreachable`, `battery_infeasible`, `curvature_violation`, ...) and the same reason is published on
`<name>/planning_stats` (`PlanningStats`: expanded nodes, search/total ms, cost, curvature violations, ...).
The accepted path is also published on `<name>/traverse_path`.

## What it cannot do (by design)
It only REQUESTS a path. It cannot move or stop the rover. Stop and safing stay on the Teensy (watchdogs, ELRS
failsafe, drive-inhibit latch). Mux priority: stop > teleop > Nav2. RTK/GNSS is never an input.

## Frames
Start and goal must be in `global_frame` (default `map`, local ENU metres, REP-105). No silent conversion.

## Humble / Jazzy
Both `createPlan` signatures are provided without `override`. Uses `nav2_util::declare_parameter_if_not_declared`,
lifecycle publishers and `add_on_set_parameters_callback`, all present in both. Re-check on a Jazzy image before
the May 2027 Humble end of support.

## Known issues surfaced by testing the core (read these)
- With sunlight on, the optimal space-time path can **dither** to dodge shadows (a move advances the sun clock
  >= 1 slot but costs less than a wait), producing cusps. The strict policy rejects such paths with
  `curvature_violation`. See PROJECT_MEMORY.md.
- Plans for goals with no route are cheap thanks to the 2D pre-check, but time-expanded failures can still be
  expensive; set `max_expansions` from Orin measurements.
