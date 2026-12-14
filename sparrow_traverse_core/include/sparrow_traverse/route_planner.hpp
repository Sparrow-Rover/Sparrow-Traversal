// route_planner.hpp - multi-waypoint routes + per-path statistics (distance, time, elevation, projected battery).
// No ROS. Used by the laptop app's backend (sparrow_plan CLI) and, later, by the ROS action server.
//
// A route is start -> w1 -> w2 -> ... planned leg by leg in the order given. Each leg is planned by the normal
// TraversePlanner (so every constraint and reject reason applies); battery state and the sun clock carry over
// from one leg to the next. If a leg is rejected, planning stops there and the earlier legs are still returned.
//
// The profile is computed ALONG THE SMOOTHED PATH (what the rover will actually be asked to drive) with the same
// speed curve as the planner. Battery numbers come from the swappable model (placeholder, NOT a measurement), so
// they are model estimates. Waits (if the planner chose any) are added at the end of the leg as a lump: the
// smoothed path does not keep their position. Traces to: MR-251 (endurance / battery), MR-241 (speed), MR-521.
#pragma once
#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>
#include "sparrow_traverse/traverse_goal.hpp"
#include "sparrow_traverse/traverse_planner.hpp"

namespace sparrow {

struct LegProfile {
  // Parallel arrays, one entry per (decimated) path sample.
  std::vector<double> dist_m, time_s, z_m, slope_deg, battery_wh;
  double distance_m = 0, time_s_total = 0, wait_s = 0;
  double start_wh = 0, end_wh = 0, min_wh = 0;  // projected, model estimate
  double max_slope_deg = 0, ascent_m = 0, descent_m = 0;
  bool below_floor = false;  // projected battery dipped under the floor (should not happen if the search enforced it)
};

struct RouteLeg {
  Vec2 from, to;
  TraverseResponse resp;
  LegProfile prof;  // empty arrays if the leg was rejected before a path existed
  SearchTrace trace;  // filled only if RouteRequest::record_trace
};

struct RouteRequest {
  Vec2 start;
  std::vector<Vec2> waypoints;
  Mode mode = Mode::Fastest;
  bool sunlight_only = false;
  double battery_wh = -1.0;  // < 0: model initial value
  bool record_trace = false;  // record every search expansion per leg (for the visualiser)
  std::size_t trace_max_records = 600000;
};

struct RouteResult {
  std::vector<RouteLeg> legs;
  int failed_leg = -1;  // index of the first rejected leg, -1 if none
  double distance_m = 0, time_s = 0, end_wh = 0, min_wh = 0, floor_wh = 0, capacity_wh = 0;
  double planning_ms = 0;
  bool ok() const { return failed_leg < 0 && !legs.empty(); }
};

class RoutePlanner {
 public:
  explicit RoutePlanner(TraversePlanner& p) : p_(p) {}

  // Statistics of a finished (smoothed) path. `lit` = shadow constraint was active (arrival cells are lit).
  LegProfile profile(const TraverseResponse& r, const TraverseConfig& cfg, double start_wh, bool lit,
                     std::size_t max_points = 600) const {
    LegProfile P;
    const HeightGrid& g = p_.grid();
    const auto& bp = p_.settings().battery;
    const PlaceholderBatteryModel bat(bp);
    const std::size_t n = r.path.size();
    P.start_wh = P.end_wh = P.min_wh = start_wh;
    if (n < 2) return P;
    auto zAt = [&](const Vec2& v) { return g.bilinear((v.x - g.origin_x) / g.cell, (v.y - g.origin_y) / g.cell); };
    const std::size_t stride = std::max<std::size_t>(1, n / max_points);
    double d = 0, t = 0, wh = start_wh;
    double zPrev = zAt(r.path[0]);
    auto push = [&](double slope) {
      P.dist_m.push_back(d); P.time_s.push_back(t); P.z_m.push_back(zPrev);
      P.slope_deg.push_back(slope); P.battery_wh.push_back(wh);
    };
    push(0.0);
    for (std::size_t i = 1; i < n; ++i) {
      const double ds = std::hypot(r.path[i].x - r.path[i - 1].x, r.path[i].y - r.path[i - 1].y);
      if (ds <= 0.0) continue;
      const double z = zAt(r.path[i]);
      const double slope = std::atan2(z - zPrev, ds) * 57.295779513082320876798;
      const double v = speedAt(cfg.speed, slope);
      const double dt = ds / v;
      wh = bat.next(wh, BatteryEdgeInfo{dt, v, slope, ds, lit, false});
      d += ds; t += dt;
      P.max_slope_deg = std::max(P.max_slope_deg, std::fabs(slope));
      if (z > zPrev) P.ascent_m += z - zPrev; else P.descent_m += zPrev - z;
      P.min_wh = std::min(P.min_wh, wh);
      zPrev = z;
      if (i % stride == 0 || i + 1 == n) push(slope);
    }
    // Waits chosen by the planner (position lost in smoothing): add as one lump at the end of the leg.
    int waits = 0;
    for (const auto& c : r.cells) waits += c.wait ? 1 : 0;
    if (waits > 0) {
      P.wait_s = waits * cfg.sun.slot_s;
      wh = bat.next(wh, BatteryEdgeInfo{P.wait_s, 0.0, 0.0, 0.0, true, true});
      t += P.wait_s;
      P.min_wh = std::min(P.min_wh, wh);
      push(0.0);
    }
    P.distance_m = d; P.time_s_total = t; P.end_wh = wh;
    P.below_floor = P.min_wh < bp.floor_wh - 1e-9;
    return P;
  }

  RouteResult plan(const RouteRequest& q) {
    RouteResult R;
    const auto& bp = p_.settings().battery;
    R.floor_wh = bp.floor_wh;
    R.capacity_wh = bp.capacity_wh;
    const TraverseConfig& cfg = (q.mode == Mode::Safest) ? p_.settings().safest : p_.settings().fastest;
    const bool lit = cfg.sun.enabled || q.sunlight_only;
    const int baseOffset = p_.settings().sun_slot_offset;
    double wh = q.battery_wh >= 0 ? std::min(q.battery_wh, bp.capacity_wh) : bp.initial_wh;
    R.end_wh = R.min_wh = wh;
    Vec2 from = q.start;
    double elapsed_s = 0;
    for (std::size_t i = 0; i < q.waypoints.size(); ++i) {
      if (lit) p_.setSunSlotOffset(baseOffset + int(std::ceil(elapsed_s / cfg.sun.slot_s)));
      RouteLeg leg;
      leg.from = from; leg.to = q.waypoints[i];
      TraverseRequest tr;
      tr.start_x = from.x; tr.start_y = from.y; tr.goal_x = leg.to.x; tr.goal_y = leg.to.y;
      tr.mode = q.mode; tr.sunlight_only = q.sunlight_only; tr.battery_wh = wh;
      if (q.record_trace) { leg.trace.max_records = q.trace_max_records; tr.trace = &leg.trace; }
      leg.resp = p_.plan(tr);
      R.planning_ms += leg.resp.total_ms;
      if (!leg.resp.ok()) {
        R.failed_leg = int(i);
        R.legs.push_back(std::move(leg));
        break;
      }
      leg.prof = profile(leg.resp, cfg, wh, lit);
      wh = leg.prof.end_wh;
      elapsed_s += leg.prof.time_s_total;
      R.distance_m += leg.prof.distance_m;
      R.time_s += leg.prof.time_s_total;
      R.min_wh = std::min(R.min_wh, leg.prof.min_wh);
      R.end_wh = wh;
      from = leg.to;
      R.legs.push_back(std::move(leg));
    }
    if (lit) p_.setSunSlotOffset(baseOffset);
    return R;
  }

 private:
  static double speedAt(const SpeedModel& m, double s_deg) {  // same curve as DemEnvironment::speedAt
    if (s_deg >= 0) return m.v0 * std::max(m.uphill_min_frac, 1.0 - m.uphill_gain * s_deg / m.slope_ref_deg);
    return m.v0 * (1.0 + m.downhill_gain * std::min(1.0, -s_deg / m.slope_ref_deg));
  }
  TraversePlanner& p_;
};

// ---------------------------------------------------------------- JSON output (for the app / standalone mode)
namespace jsonw {
inline std::string num(double v) {
  if (!std::isfinite(v)) return "null";
  std::ostringstream o;
  o.precision(9);
  o << v;
  return o.str();
}
inline std::string str(const std::string& s) {
  std::string o = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if (static_cast<unsigned char>(c) < 0x20) o += ' ';
    else o += c;
  }
  return o + "\"";
}
inline std::string arr(const std::vector<double>& v) {
  std::string o = "[";
  for (std::size_t i = 0; i < v.size(); ++i) { if (i) o += ","; o += num(v[i]); }
  return o + "]";
}
}  // namespace jsonw

inline std::string toJson(const RouteResult& R, Mode mode, bool sunlight) {
  using namespace jsonw;
  std::string o = "{\"schema\":\"sparrow-route-1\",\"mode\":" + str(toString(mode)) +
                  ",\"sunlight_only\":" + (sunlight ? "true" : "false") + ",\"ok\":" + (R.ok() ? "true" : "false") +
                  ",\"failed_leg\":" + std::to_string(R.failed_leg) + ",\"distance_m\":" + num(R.distance_m) +
                  ",\"time_s\":" + num(R.time_s) + ",\"battery_end_wh\":" + num(R.end_wh) +
                  ",\"battery_min_wh\":" + num(R.min_wh) + ",\"battery_floor_wh\":" + num(R.floor_wh) +
                  ",\"battery_capacity_wh\":" + num(R.capacity_wh) + ",\"battery_is_estimate\":true" +
                  ",\"planning_ms\":" + num(R.planning_ms) + ",\"legs\":[";
  for (std::size_t i = 0; i < R.legs.size(); ++i) {
    const RouteLeg& L = R.legs[i];
    const TraverseResponse& r = L.resp;
    if (i) o += ",";
    o += "{\"index\":" + std::to_string(i) + ",\"from\":[" + num(L.from.x) + "," + num(L.from.y) + "],\"to\":[" +
         num(L.to.x) + "," + num(L.to.y) + "],\"ok\":" + (r.ok() ? "true" : "false") +
         ",\"reject\":" + str(toString(r.reject)) + ",\"message\":" + str(r.message) +
         ",\"search_status\":" + str(toString(r.search_status)) + ",\"expanded\":" + std::to_string(r.expanded) +
         ",\"planning_ms\":" + num(r.planning_ms) + ",\"total_ms\":" + num(r.total_ms) +
         ",\"corners\":" + std::to_string(r.corners) + ",\"curvature_violations\":" + std::to_string(r.curvature_violations) +
         ",\"max_curvature\":" + num(r.max_curvature) + ",\"path\":[";
    for (std::size_t k = 0; k < r.path.size(); ++k) {
      if (k) o += ",";
      o += "[" + num(r.path[k].x) + "," + num(r.path[k].y) + "]";
    }
    o += "]";
    const LegProfile& P = L.prof;
    o += ",\"stats\":{\"distance_m\":" + num(P.distance_m) + ",\"time_s\":" + num(P.time_s_total) +
         ",\"wait_s\":" + num(P.wait_s) + ",\"max_slope_deg\":" + num(P.max_slope_deg) +
         ",\"ascent_m\":" + num(P.ascent_m) + ",\"descent_m\":" + num(P.descent_m) +
         ",\"battery_start_wh\":" + num(P.start_wh) + ",\"battery_end_wh\":" + num(P.end_wh) +
         ",\"battery_min_wh\":" + num(P.min_wh) + ",\"below_floor\":" + (P.below_floor ? "true" : "false") + "}" +
         ",\"profile\":{\"dist_m\":" + arr(P.dist_m) + ",\"time_s\":" + arr(P.time_s) + ",\"z_m\":" + arr(P.z_m) +
         ",\"slope_deg\":" + arr(P.slope_deg) + ",\"battery_wh\":" + arr(P.battery_wh) + "}}";
  }
  return o + "]}";
}

}  // namespace sparrow
