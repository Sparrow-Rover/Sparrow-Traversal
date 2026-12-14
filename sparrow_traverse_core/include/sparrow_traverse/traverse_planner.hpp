// traverse_planner.hpp - the ROS-free planning service wrapped by the Nav2 plugin (step 5).
//
// Pipeline per request:  bounds -> geofence -> keep-out -> cheap 2D reachability pre-check -> (sunlight) goal
// ever lit -> space-time A* -> (on failure) diagnose why -> fillet smoothing -> STRICT re-validation of the
// smoothed path -> curvature check.  Every rejection carries a machine-readable reason.
// Nav2 (and the phone UI) can only REQUEST a plan with this. Nothing here moves or stops the rover.
// Traces to: MR-521 (plan/replan time reported), MR-551 (geofence), MR-552 (obstacles: TBD in costmap layer),
//            MR-233/MR-231 (slope limits), MR-621 (min turn radius), MR-251 (battery feasibility).
#pragma once
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "sparrow_traverse/battery_model.hpp"
#include "sparrow_traverse/dem_environment.hpp"
#include "sparrow_traverse/path_smoothing.hpp"
#include "sparrow_traverse/static_search.hpp"
#include "sparrow_traverse/sunlight.hpp"

namespace sparrow {

enum class Reject {
  None,
  OutsideGrid,
  OutsideGeofence,
  StartKeepOut,
  GoalKeepOut,
  GoalUnreachable,      // no route even ignoring shadows and battery (slope limits / keep-out / terrain)
  GoalNeverLit,         // sunlight on: goal cell is in shadow for every remaining slot
  BatteryInfeasible,    // a route exists without the battery floor but not with it
  NoRouteInHorizon,     // a route exists geometrically but not within shadows / the time horizon
  SearchLimit,          // node or expansion cap hit before an answer (not a statement about feasibility)
  SmoothedPathInvalid,  // smoothed path violates keep-out or the slope limit even after margin retries
  CurvatureViolation    // path needs a turn tighter than r_min (and reject_on_curvature is set)
};

inline const char* toString(Reject r) {
  switch (r) {
    case Reject::None: return "none";
    case Reject::OutsideGrid: return "outside_grid";
    case Reject::OutsideGeofence: return "outside_geofence";
    case Reject::StartKeepOut: return "start_in_keepout";
    case Reject::GoalKeepOut: return "goal_in_keepout";
    case Reject::GoalUnreachable: return "goal_unreachable";
    case Reject::GoalNeverLit: return "goal_never_lit";
    case Reject::BatteryInfeasible: return "battery_infeasible";
    case Reject::NoRouteInHorizon: return "no_route_in_horizon";
    case Reject::SearchLimit: return "search_limit";
    case Reject::SmoothedPathInvalid: return "smoothed_path_invalid";
    case Reject::CurvatureViolation: return "curvature_violation";
  }
  return "?";
}

struct Polygon {
  std::vector<Vec2> v;  // closed implicitly
  bool empty() const { return v.size() < 3; }
  bool contains(double x, double y) const {  // even-odd rule
    bool in = false;
    for (std::size_t i = 0, j = v.size() - 1; i < v.size(); j = i++)
      if (((v[i].y > y) != (v[j].y > y)) && (x < (v[j].x - v[i].x) * (y - v[i].y) / (v[j].y - v[i].y) + v[i].x)) in = !in;
    return in;
  }
};

struct PlannerSettings {
  TraverseConfig fastest = TraverseConfig::fastest();
  TraverseConfig safest = TraverseConfig::safest();
  PlaceholderBatteryParams battery;          // used when a mode's battery.enabled is true
  double r_min_m = 1.0;                      // minimum turn radius. MR-621 (wheel config). TBD for tracks (MR-622).
  double output_step_m = 0.25;               // spacing of the returned path samples. TBD - placeholder.
  bool reject_on_curvature = true;           // never hand the controller a path it cannot drive
  double smoothing_margin_step_deg = 2.0;    // climb-limit reduction per re-plan if the smoothed path breaks the limit
  int smoothing_retries = 2;                 // TBD - placeholder
  int sun_slot_offset = 0;                   // mission-clock slot of "now" in the sun schedule
};

struct TraverseRequest {
  double start_x = 0, start_y = 0;  // map-frame ENU metres
  double goal_x = 0, goal_y = 0;
  Mode mode = Mode::Fastest;
  bool sunlight_only = false;       // force the shadow constraint on even if the config default is off
  double battery_wh = -1.0;         // current state of charge; < 0 = use the model's initial value
  SearchTrace* trace = nullptr;     // optional: filled with the search that produced the returned path (visualisation)
};

struct TraverseResponse {
  Reject reject = Reject::None;
  SearchStatus search_status = SearchStatus::NoRoute;
  std::string message;
  std::vector<Vec2> path;           // smoothed, map-frame metres (empty on rejection)
  std::vector<double> kappa;        // curvature per path sample
  std::vector<PathNode> cells;      // raw grid path (for debugging / UI overlay)
  // statistics (always filled as far as the pipeline got)
  std::size_t expanded = 0, generated = 0, nodes_used = 0;
  double planning_ms = 0;           // search only
  double total_ms = 0;              // whole pipeline including validation + smoothing
  double cost = 0;                  // seconds-equivalent cost of the raw path
  double length_m = 0;              // smoothed length
  double battery_at_goal_wh = 0;
  int corners = 0, curvature_violations = 0;
  double max_curvature = 0;
  double max_slope_deg = 0;         // smoothed path re-check
  int replans_for_margin = 0;
  bool ok() const { return reject == Reject::None; }
};

class TraversePlanner {
 public:
  TraversePlanner(HeightGrid grid, PlannerSettings settings = {})
      : grid_(std::move(grid)), set_(std::move(settings)),
        keep_(std::size_t(grid_.w) * std::size_t(grid_.h), 0), geo_mask_(keep_.size(), 0),
        battery_(set_.battery),
        ws_(std::max(set_.fastest.search.max_nodes, set_.safest.search.max_nodes)) {}

  const HeightGrid& grid() const { return grid_; }
  const PlannerSettings& settings() const { return set_; }

  // ---- constraints (invalidate cached environments) ----
  void clearKeepout() { std::fill(keep_.begin(), keep_.end(), 0); invalidate(); }
  void setKeepoutMask(const std::vector<std::uint8_t>& m) { if (m.size() == keep_.size()) { keep_ = m; invalidate(); } }
  void addKeepoutRect(double x0, double y0, double x1, double y1) {  // map-frame metres, inclusive
    const int ax = int(std::floor((std::min(x0, x1) - grid_.origin_x) / grid_.cell + 0.5));
    const int bx = int(std::floor((std::max(x0, x1) - grid_.origin_x) / grid_.cell + 0.5));
    const int ay = int(std::floor((std::min(y0, y1) - grid_.origin_y) / grid_.cell + 0.5));
    const int by = int(std::floor((std::max(y0, y1) - grid_.origin_y) / grid_.cell + 0.5));
    for (int y = std::max(0, ay); y <= std::min(grid_.h - 1, by); ++y)
      for (int x = std::max(0, ax); x <= std::min(grid_.w - 1, bx); ++x) keep_[grid_.idx(x, y)] = 1;
    invalidate();
  }
  void setGeofence(Polygon p) {
    geofence_ = std::move(p);
    std::fill(geo_mask_.begin(), geo_mask_.end(), 0);
    if (!geofence_.empty())  // cells outside the polygon are keep-out, so no path can leave it
      for (int y = 0; y < grid_.h; ++y)
        for (int x = 0; x < grid_.w; ++x)
          if (!geofence_.contains(grid_.origin_x + x * grid_.cell, grid_.origin_y + y * grid_.cell)) geo_mask_[grid_.idx(x, y)] = 1;
    invalidate();
  }
  void setSunSlotOffset(int nslots) { set_.sun_slot_offset = nslots; invalidate(); }

  TraverseResponse plan(const TraverseRequest& req) {
    const auto t0 = std::chrono::steady_clock::now();
    TraverseResponse r = planImpl(req);
    r.total_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return r;
  }

 private:
  static constexpr double kRad2Deg = 57.295779513082320876798;

  struct Cell { int x, y; };
  bool toCell(double mx, double my, Cell& c) const {
    c.x = int(std::lround((mx - grid_.origin_x) / grid_.cell));
    c.y = int(std::lround((my - grid_.origin_y) / grid_.cell));
    return grid_.in(c.x, c.y);
  }
  bool blocked(int x, int y) const { return keep_[grid_.idx(x, y)] || geo_mask_[grid_.idx(x, y)]; }
  std::vector<std::uint8_t> effectiveKeepout() const {
    std::vector<std::uint8_t> k(keep_.size());
    for (std::size_t i = 0; i < k.size(); ++i) k[i] = (keep_[i] || geo_mask_[i]) ? 1 : 0;
    return k;
  }
  void invalidate() { for (auto& e : envs_) e.reset(); }
  const SunlightSchedule* sun(const TraverseConfig& cfg) {
    if (!sun_) sun_ = std::make_unique<SunlightSchedule>(grid_, cfg.sun);
    return sun_.get();
  }
  // Cached environments keyed by (mode, sunlight, battery).
  const DemEnvironment& env(Mode m, bool useSun, bool useBattery) {
    const int key = (m == Mode::Safest ? 4 : 0) + (useSun ? 2 : 0) + (useBattery ? 1 : 0);
    if (!envs_[std::size_t(key)]) {
      const TraverseConfig& base = (m == Mode::Safest) ? set_.safest : set_.fastest;
      envs_[std::size_t(key)] = makeEnv(base, useSun, useBattery);
    }
    return *envs_[std::size_t(key)];
  }
  std::unique_ptr<DemEnvironment> makeEnv(const TraverseConfig& cfg, bool useSun, bool useBattery) {
    auto e = std::make_unique<DemEnvironment>(grid_, cfg, effectiveKeepout(), useSun ? sun(cfg) : nullptr,
                                              useBattery ? &battery_ : nullptr);
    e->setSunSlotOffset(set_.sun_slot_offset);
    return e;
  }

  TraverseResponse reject(TraverseResponse r, Reject why, const std::string& msg) {
    r.reject = why;
    r.message = msg;
    r.path.clear();
    r.kappa.clear();
    return r;
  }

  TraverseResponse planImpl(const TraverseRequest& q) {
    TraverseResponse r;
    const TraverseConfig& cfg = (q.mode == Mode::Safest) ? set_.safest : set_.fastest;
    const bool useSun = cfg.sun.enabled || q.sunlight_only;
    const bool useBat = cfg.battery.enabled;
    if (q.battery_wh >= 0.0) battery_.setInitialWh(q.battery_wh);

    Cell s, g;
    if (!toCell(q.start_x, q.start_y, s) || !toCell(q.goal_x, q.goal_y, g))
      return reject(r, Reject::OutsideGrid, "start or goal lies outside the height grid");
    if (!geofence_.empty() && (!geofence_.contains(q.start_x, q.start_y) || !geofence_.contains(q.goal_x, q.goal_y)))
      return reject(r, Reject::OutsideGeofence, "start or goal lies outside the geofence");
    if (keep_[grid_.idx(s.x, s.y)]) return reject(r, Reject::StartKeepOut, "start cell is in a keep-out region");
    if (keep_[grid_.idx(g.x, g.y)]) return reject(r, Reject::GoalKeepOut, "goal cell is in a keep-out region");
    if (blocked(s.x, s.y)) return reject(r, Reject::OutsideGeofence, "start cell is outside the geofence");
    if (blocked(g.x, g.y)) return reject(r, Reject::OutsideGeofence, "goal cell is outside the geofence");

    // Cheap 2D pre-check: ignores shadows and battery. An impossible goal fails here in milliseconds instead of
    // exhausting the time-expanded search (the dominant cost found in the step 2 benchmark).
    {
      const DemEnvironment& flat = env(q.mode, false, false);
      auto st = staticAStar(flat, s.x, s.y, g.x, g.y);
      r.expanded += st.expanded;
      if (!st.found)
        return reject(r, Reject::GoalUnreachable, "no route under the slope limits and keep-out, ignoring shadows and battery");
    }
    if (useSun) {
      const SunlightSchedule* sch = sun(cfg);
      bool ever = false;
      for (int t = set_.sun_slot_offset; t < sch->horizon() && !ever; ++t) ever = sch->lit(g.x, g.y, t);
      if (!ever) return reject(r, Reject::GoalNeverLit, "goal cell is in shadow for the whole remaining horizon");
    }

    SearchOptions opt;
    opt.use_heuristic = cfg.search.use_heuristic;
    opt.max_expansions = cfg.search.max_expansions;
    opt.battery_eps = battery_eps_;
    opt.trace = q.trace;  // cleared by planSpaceTime at the start of each attempt, so the last attempt's search remains

    TraverseConfig work = cfg;
    std::unique_ptr<DemEnvironment> retryEnv;
    for (int attempt = 0; attempt <= set_.smoothing_retries; ++attempt) {
      const DemEnvironment* e;
      if (attempt == 0) {
        e = &env(q.mode, useSun, useBat);
      } else {
        work.slope.climb_deg = std::max(1.0, cfg.slope.climb_deg - attempt * set_.smoothing_margin_step_deg);
        retryEnv = makeEnv(work, useSun, useBat);
        e = retryEnv.get();
        r.replans_for_margin = attempt;
      }
      SearchResult sr = planSpaceTime(*e, s.x, s.y, g.x, g.y, ws_, opt);
      r.search_status = sr.status;
      r.expanded += sr.expanded;
      r.generated += sr.generated;
      r.nodes_used = sr.nodes_used;
      r.planning_ms += sr.planning_ms;
      if (sr.status == SearchStatus::NodeLimit || sr.status == SearchStatus::ExpansionLimit)
        return reject(r, Reject::SearchLimit, std::string("search stopped at its cap: ") + toString(sr.status));
      if (sr.status != SearchStatus::Found) return diagnose(std::move(r), q, cfg, s, g, useSun, useBat, opt);

      r.cost = sr.cost;
      r.cells = sr.path;
      r.battery_at_goal_wh = sr.path.back().battery;
      SmoothedPath sm = smoothPath(pathToMetres(grid_, sr.path), set_.r_min_m, set_.output_step_m);
      auto k = effectiveKeepout();
      SmoothedCheck chk = checkSmoothedPath(grid_, &k, cfg.slope, sm);  // check against the ORIGINAL limit
      r.max_slope_deg = chk.max_slope_deg;
      r.corners = sm.corners;
      r.curvature_violations = int(sm.violations.size());
      r.max_curvature = sm.max_curvature;
      r.length_m = sm.length_m;
      if (!chk.ok()) {
        if (attempt < set_.smoothing_retries) continue;  // re-plan with a slope margin
        r.path = sm.pts;
        r.kappa = sm.kappa;
        return reject(r, Reject::SmoothedPathInvalid,
                      "smoothed path breaks the keep-out/slope limit even after " + std::to_string(attempt) + " margin re-plans");
      }
      r.path = std::move(sm.pts);
      r.kappa = std::move(sm.kappa);
      if (!sm.violations.empty() && set_.reject_on_curvature) {
        r.message = std::to_string(sm.violations.size()) + " corner(s) need a turn radius below r_min";
        r.reject = Reject::CurvatureViolation;  // path is kept in the response for inspection
        return r;
      }
      return r;
    }
    return reject(r, Reject::SmoothedPathInvalid, "unreachable");  // loop always returns
  }

  // The full search found no route although the 2D pre-check did: say why, within the same expansion cap.
  TraverseResponse diagnose(TraverseResponse r, const TraverseRequest& q, const TraverseConfig& cfg, const Cell& s,
                            const Cell& g, bool useSun, bool useBat, SearchOptions opt) {
    if (useBat) {
      auto probe = planSpaceTime(env(q.mode, useSun, false), s.x, s.y, g.x, g.y, ws_, opt);
      r.expanded += probe.expanded;
      if (probe.status == SearchStatus::Found)
        return reject(r, Reject::BatteryInfeasible, "a route exists but it crosses the battery floor");
      if (probe.status != SearchStatus::NoRoute)
        return reject(r, Reject::SearchLimit, "diagnosis stopped at its cap; cause of failure undetermined");
    }
    (void)cfg;
    return reject(r, useSun ? Reject::NoRouteInHorizon : Reject::GoalUnreachable,
                  useSun ? "no route fits the shadow schedule within the horizon" : "no route");
  }

  HeightGrid grid_;
  PlannerSettings set_;
  std::vector<std::uint8_t> keep_, geo_mask_;
  Polygon geofence_;
  PlaceholderBatteryModel battery_;
  std::unique_ptr<SunlightSchedule> sun_;
  std::array<std::unique_ptr<DemEnvironment>, 8> envs_;
  SearchWorkspace ws_;
  double battery_eps_ = 0.0;

 public:
  void setBatteryEps(double e) { battery_eps_ = e; }
};

}  // namespace sparrow
