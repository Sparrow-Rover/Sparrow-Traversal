# Published once per createPlan call, accepted or rejected. Traces to MR-521 (replan time).
std_msgs/Header header
bool success
string reject_reason        # "none" or a Reject name, e.g. goal_unreachable, battery_infeasible
string message
string search_status        # found / no_route / node_limit / expansion_limit / ...
string mode                 # fastest / safest
bool sunlight               # shadow constraint active for this plan
uint32 expanded             # nodes expanded (2D pre-check + search)
uint32 generated
uint32 nodes_used           # search labels stored (memory bound)
float64 search_ms           # space-time search only
float64 total_ms            # whole pipeline: validation + search + smoothing + re-check
float64 cost                # raw-path cost (seconds-equivalent)
float64 length_m            # smoothed path length
float64 battery_at_goal_wh  # model estimate, NOT a measurement
uint32 corners
uint32 curvature_violations # corners needing a radius below r_min
float64 max_curvature       # 1/m
float64 max_slope_deg       # re-checked on the smoothed samples
uint32 path_samples
