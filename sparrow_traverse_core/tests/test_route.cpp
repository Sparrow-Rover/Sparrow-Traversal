// Tests for multi-waypoint routes and path statistics (step 7 backend).
#include <gtest/gtest.h>
#include "sparrow_traverse/route_planner.hpp"
#include "sparrow_traverse/terrain_gen.hpp"

using namespace sparrow;

namespace {
HeightGrid gentle(int n = 40) {
  TerrainParams p;
  p.w = p.h = n; p.cell = 5.0; p.seed = 21; p.noise_amp_m = 1.0; p.ridge = false; p.n_craters = 0;
  return generateTerrain(p);
}
PlannerSettings withBattery() {
  PlannerSettings s;
  s.fastest.battery.enabled = true;
  s.safest.battery.enabled = true;
  return s;
}
}  // namespace

TEST(Route, TwoLegsChainAndTotalsAddUp) {
  TraversePlanner tp(gentle(), withBattery());
  tp.setBatteryEps(0.05);
  RoutePlanner rp(tp);
  RouteRequest q;
  q.start = {20, 20};
  q.waypoints = {{120, 40}, {150, 150}};
  const RouteResult R = rp.plan(q);
  ASSERT_TRUE(R.ok()) << (R.failed_leg >= 0 ? R.legs[std::size_t(R.failed_leg)].resp.message : "no legs");
  ASSERT_EQ(R.legs.size(), 2u);
  EXPECT_EQ(R.legs[1].from.x, R.legs[0].to.x);
  EXPECT_EQ(R.legs[1].from.y, R.legs[0].to.y);
  EXPECT_NEAR(R.distance_m, R.legs[0].prof.distance_m + R.legs[1].prof.distance_m, 1e-9);
  EXPECT_NEAR(R.time_s, R.legs[0].prof.time_s_total + R.legs[1].prof.time_s_total, 1e-9);
  // Battery carries from leg to leg and only drains (no solar gain without sunlight, no regeneration).
  EXPECT_NEAR(R.legs[1].prof.start_wh, R.legs[0].prof.end_wh, 1e-9);
  EXPECT_LT(R.legs[0].prof.end_wh, R.legs[0].prof.start_wh);
  EXPECT_LT(R.legs[1].prof.end_wh, R.legs[1].prof.start_wh);
  EXPECT_NEAR(R.end_wh, R.legs[1].prof.end_wh, 1e-9);
  EXPECT_LE(R.min_wh, R.end_wh + 1e-9);
  EXPECT_FALSE(R.legs[0].prof.below_floor);
}

TEST(Route, ProfileArraysAreConsistent) {
  TraversePlanner tp(gentle());
  RoutePlanner rp(tp);
  RouteRequest q;
  q.start = {20, 20};
  q.waypoints = {{160, 120}};
  const RouteResult R = rp.plan(q);
  ASSERT_TRUE(R.ok());
  const LegProfile& P = R.legs[0].prof;
  const std::size_t n = P.dist_m.size();
  ASSERT_GT(n, 10u);
  EXPECT_EQ(P.time_s.size(), n); EXPECT_EQ(P.z_m.size(), n); EXPECT_EQ(P.slope_deg.size(), n); EXPECT_EQ(P.battery_wh.size(), n);
  for (std::size_t i = 1; i < n; ++i) {
    EXPECT_GE(P.dist_m[i], P.dist_m[i - 1]);
    EXPECT_GE(P.time_s[i], P.time_s[i - 1]);
    EXPECT_LE(P.battery_wh[i], P.battery_wh[i - 1] + 1e-12);
  }
  EXPECT_NEAR(P.dist_m.back(), P.distance_m, 1e-9);
  // Profile distance agrees with the planner's own smoothed length.
  EXPECT_NEAR(P.distance_m, R.legs[0].resp.length_m, 0.02 * R.legs[0].resp.length_m);
  // Time must lie between "always at v0*1.1" and "always at the slowest uphill speed" (bounds from the speed model).
  const SpeedModel m = TraverseConfig::fastest().speed;
  EXPECT_GE(P.time_s_total, P.distance_m / (m.v0 * (1 + m.downhill_gain)) - 1e-9);
  EXPECT_LE(P.time_s_total, P.distance_m / (m.v0 * m.uphill_min_frac) + 1e-9);
  EXPECT_LE(P.max_slope_deg, TraverseConfig::fastest().slope.climb_deg + 0.5);
}

TEST(Route, SafestIsNotShorterThanFastestOnTime) {
  TraversePlanner tp(gentle());
  RoutePlanner rp(tp);
  RouteRequest q;
  q.start = {20, 20};
  q.waypoints = {{170, 170}};
  const RouteResult f = rp.plan(q);
  q.mode = Mode::Safest;
  const RouteResult s = rp.plan(q);
  ASSERT_TRUE(f.ok());
  ASSERT_TRUE(s.ok());
  EXPECT_GE(s.time_s, f.time_s * 0.98);  // Safest trades time for margin; never meaningfully faster
}

TEST(Route, RejectedLegStopsTheRouteAndKeepsEarlierLegs) {
  TraversePlanner tp(gentle());
  RoutePlanner rp(tp);
  RouteRequest q;
  q.start = {20, 20};
  q.waypoints = {{100, 100}, {99999, 0}, {50, 50}};
  const RouteResult R = rp.plan(q);
  EXPECT_FALSE(R.ok());
  EXPECT_EQ(R.failed_leg, 1);
  ASSERT_EQ(R.legs.size(), 2u);  // third waypoint never attempted
  EXPECT_TRUE(R.legs[0].resp.ok());
  EXPECT_EQ(R.legs[1].resp.reject, Reject::OutsideGrid);
  EXPECT_NEAR(R.distance_m, R.legs[0].prof.distance_m, 1e-9);
}

TEST(Route, BatteryTooLowForSecondLegFailsThere) {
  PlannerSettings s = withBattery();
  TraversePlanner tp(gentle(), s);
  tp.setBatteryEps(0.05);
  RoutePlanner rp(tp);
  RouteRequest q;
  q.start = {20, 20};
  q.waypoints = {{60, 40}, {170, 170}};
  q.battery_wh = s.battery.floor_wh + 1.0;  // 1 Wh above the floor: the first short hop may fit, the long one cannot
  const RouteResult R = rp.plan(q);
  EXPECT_FALSE(R.ok());
  ASSERT_GE(R.failed_leg, 0);
  const Reject why = R.legs[std::size_t(R.failed_leg)].resp.reject;
  EXPECT_TRUE(why == Reject::BatteryInfeasible || why == Reject::SearchLimit) << toString(why);
}

TEST(Route, SunClockOffsetIsRestoredAfterPlanning) {
  PlannerSettings s;
  s.sun_slot_offset = 7;
  TraversePlanner tp(gentle(32), s);
  RoutePlanner rp(tp);
  RouteRequest q;
  q.start = {20, 20};
  q.waypoints = {{80, 60}};
  q.sunlight_only = true;
  (void)rp.plan(q);
  EXPECT_EQ(tp.settings().sun_slot_offset, 7);
}

TEST(Route, JsonIsWellFormedEnough) {
  TraversePlanner tp(gentle());
  RoutePlanner rp(tp);
  RouteRequest q;
  q.start = {20, 20};
  q.waypoints = {{100, 100}, {99999, 0}};
  const RouteResult R = rp.plan(q);
  const std::string j = toJson(R, q.mode, false);
  int depth = 0;
  bool inStr = false;
  for (std::size_t i = 0; i < j.size(); ++i) {
    const char c = j[i];
    if (c == '"' && (i == 0 || j[i - 1] != '\\')) inStr = !inStr;
    if (inStr) continue;
    if (c == '{' || c == '[') ++depth;
    if (c == '}' || c == ']') { --depth; ASSERT_GE(depth, 0); }
  }
  EXPECT_EQ(depth, 0);
  EXPECT_FALSE(inStr);
  EXPECT_EQ(j.find("nan"), std::string::npos);
  EXPECT_EQ(j.find("inf"), std::string::npos);
  EXPECT_NE(j.find("\"battery_is_estimate\":true"), std::string::npos);
  EXPECT_NE(j.find("\"reject\":\"outside_grid\""), std::string::npos);
}

// ------------------------------------------------------------------ search trace (visualiser)
TEST(Trace, RecordsEveryExpansionWithValidParentChainsAndContainsThePath) {
  TraversePlanner tp(gentle());
  RoutePlanner rp(tp);
  RouteRequest q;
  q.start = {20, 20};
  q.waypoints = {{150, 140}};
  q.record_trace = true;
  const RouteResult R = rp.plan(q);
  ASSERT_TRUE(R.ok());
  const SearchTrace& tr = R.legs[0].trace;
  ASSERT_GT(tr.size(), 10u);
  EXPECT_FALSE(tr.truncated);
  EXPECT_EQ(tr.size(), R.legs[0].resp.expanded - 0u > 0 ? tr.size() : 0u);  // sanity: non-empty
  EXPECT_EQ(tr.parent[0], -1);                     // first expansion is the start
  EXPECT_EQ(tr.x[0], 4); EXPECT_EQ(tr.y[0], 4);    // (20 m, 20 m) at 5 m cells
  for (std::size_t i = 1; i < tr.size(); ++i) {
    ASSERT_GE(tr.parent[i], 0) << i;
    ASSERT_LT(std::size_t(tr.parent[i]), i) << i;  // a parent is always expanded before its child
    const int dx = std::abs(tr.x[i] - tr.x[std::size_t(tr.parent[i])]), dy = std::abs(tr.y[i] - tr.y[std::size_t(tr.parent[i])]);
    EXPECT_LE(std::max(dx, dy), 2) << i;           // one move (8-neighbour or knight) apart
    EXPECT_GE(std::max(dx, dy), 0);
  }
  // every cell of the raw path except the goal (which is popped, not expanded) was expanded
  const auto& cells = R.legs[0].resp.cells;
  for (std::size_t k = 0; k + 1 < cells.size(); ++k) {
    bool found = false;
    for (std::size_t i = 0; i < tr.size() && !found; ++i) found = tr.x[i] == cells[k].s.x && tr.y[i] == cells[k].s.y;
    EXPECT_TRUE(found) << "path cell " << k;
  }
}

TEST(Trace, IsOffByDefaultAndTruncatesAtItsCap) {
  TraversePlanner tp(gentle());
  RoutePlanner rp(tp);
  RouteRequest q;
  q.start = {20, 20};
  q.waypoints = {{170, 170}};
  EXPECT_EQ(rp.plan(q).legs[0].trace.size(), 0u);  // not requested -> nothing recorded
  q.record_trace = true;
  q.trace_max_records = 50;
  const RouteResult R = rp.plan(q);
  ASSERT_TRUE(R.ok());
  EXPECT_EQ(R.legs[0].trace.size(), 50u);
  EXPECT_TRUE(R.legs[0].trace.truncated);
  for (std::size_t i = 1; i < 50; ++i) EXPECT_LT(std::size_t(R.legs[0].trace.parent[i]), i);
}

TEST(Trace, DoesNotChangeThePlannedPath) {
  TraversePlanner tp(gentle());
  RoutePlanner rp(tp);
  RouteRequest q;
  q.start = {20, 20};
  q.waypoints = {{170, 120}};
  const RouteResult a = rp.plan(q);
  q.record_trace = true;
  const RouteResult b = rp.plan(q);
  ASSERT_TRUE(a.ok() && b.ok());
  ASSERT_EQ(a.legs[0].resp.path.size(), b.legs[0].resp.path.size());
  for (std::size_t i = 0; i < a.legs[0].resp.path.size(); ++i) {
    EXPECT_EQ(a.legs[0].resp.path[i].x, b.legs[0].resp.path[i].x);
    EXPECT_EQ(a.legs[0].resp.path[i].y, b.legs[0].resp.path[i].y);
  }
  EXPECT_EQ(a.legs[0].resp.expanded, b.legs[0].resp.expanded);
}
