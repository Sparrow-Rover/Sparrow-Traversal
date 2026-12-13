// Step 3: smoothing + curvature check. The Ackermann limit (1 m min turn radius) must be REPORTED, not ignored.
#include <gtest/gtest.h>
#include <cmath>
#include "sparrow_traverse/dem_environment.hpp"
#include "sparrow_traverse/path_smoothing.hpp"
#include "sparrow_traverse/terrain_gen.hpp"

using namespace sparrow;

namespace {
// Menger curvature of three points.
double menger(const Vec2& a, const Vec2& b, const Vec2& c) {
  const double ab = std::hypot(b.x - a.x, b.y - a.y), bc = std::hypot(c.x - b.x, c.y - b.y), ca = std::hypot(a.x - c.x, a.y - c.y);
  const double area2 = std::fabs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
  return 2.0 * area2 / (ab * bc * ca);
}
}  // namespace

TEST(Smoothing, StraightPathHasNoCornersOrViolations) {
  auto s = smoothPath({{0, 0}, {10, 0}, {20, 0}}, 1.0);  // note: collinear interior vertex
  EXPECT_EQ(s.violations.size(), 0u);
  EXPECT_DOUBLE_EQ(s.max_curvature, 0.0);
  EXPECT_NEAR(s.length_m, 20.0, 1e-9);
}

TEST(Smoothing, RightAngleWithLongLegsGetsExactMinRadiusArc) {
  auto s = smoothPath({{0, 0}, {10, 0}, {10, 10}}, 1.0, 0.05);
  EXPECT_EQ(s.corners, 1);
  EXPECT_TRUE(s.violations.empty());
  EXPECT_NEAR(s.max_curvature, 1.0, 1e-12);  // exactly at the limit, not above it
  EXPECT_NEAR(s.length_m, 20.0 - 2.0 + M_PI / 2.0, 1e-2);
  // Independent check: Menger curvature of consecutive sampled arc points equals 1/R.
  int arcs = 0;
  for (std::size_t i = 1; i + 1 < s.pts.size(); ++i)
    if (s.kappa[i - 1] > 0 && s.kappa[i] > 0 && s.kappa[i + 1] > 0) {
      EXPECT_NEAR(menger(s.pts[i - 1], s.pts[i], s.pts[i + 1]), 1.0, 0.03);
      ++arcs;
    }
  EXPECT_GT(arcs, 10);
}

TEST(Smoothing, RightAngleWithShortLegsIsReportedNotHidden) {
  // 0.5 m legs: a 1 m fillet needs tangent 1.0 m, only 0.5 m available at an end-adjacent corner... (legs are
  // endpoint segments so full length is available: 0.5 m) -> achieved radius 0.5/tan(45 deg) = 0.5 m, curvature 2.
  auto s = smoothPath({{0, 0}, {0.5, 0}, {0.5, 0.5}}, 1.0, 0.02);
  ASSERT_EQ(s.violations.size(), 1u);
  const auto& v = s.violations[0];
  EXPECT_NEAR(v.turn_deg, 90.0, 1e-6);
  EXPECT_NEAR(v.needed_tangent_m, 1.0, 1e-9);
  EXPECT_NEAR(v.available_tangent_m, 0.5, 1e-9);
  EXPECT_NEAR(v.available_radius_m, 0.5, 1e-9);
  EXPECT_NEAR(v.curvature, 2.0, 1e-9);
  EXPECT_GT(s.max_curvature, 1.0);
}

TEST(Smoothing, StaircaseOfShortSegmentsIsAllViolations) {
  std::vector<Vec2> st;
  for (int i = 0; i < 6; ++i) { st.push_back({0.5 * i, 0.5 * i}); st.push_back({0.5 * (i + 1), 0.5 * i}); }
  auto s = smoothPath(st, 1.0, 0.02);
  EXPECT_EQ(int(s.violations.size()), s.corners);
  EXPECT_GT(s.corners, 5);
  for (auto& v : s.violations) EXPECT_GT(v.curvature, 1.0);
}

TEST(Smoothing, SamplesAreContinuousAndSpacedByAtMostStep) {
  auto s = smoothPath({{0, 0}, {6, 0}, {6, 6}, {12, 9}}, 1.0, 0.1);
  for (std::size_t i = 1; i < s.pts.size(); ++i)
    EXPECT_LE(std::hypot(s.pts[i].x - s.pts[i - 1].x, s.pts[i].y - s.pts[i - 1].y), 0.1 + 1e-9);
  EXPECT_TRUE(s.violations.empty());
}

TEST(Smoothing, CheckCatchesCornerCutThroughKeepOut) {
  HeightGrid g(14, 14, 1.0);
  std::vector<std::uint8_t> keep(14 * 14, 0);
  keep[g.idx(9, 1)] = 1;  // inside the corner a radius-3 fillet cuts off, but not on the original path
  auto poly = std::vector<Vec2>{{0, 0}, {10, 0}, {10, 10}};
  auto s = smoothPath(poly, 3.0, 0.05);
  auto c = checkSmoothedPath(g, &keep, SlopeLimits{}, s);
  EXPECT_GT(c.keepout_hits, 0);
  auto sharp = smoothPath(poly, 0.5, 0.05);  // a tight fillet stays clear of it
  EXPECT_EQ(checkSmoothedPath(g, &keep, SlopeLimits{}, sharp).keepout_hits, 0);
}

TEST(Smoothing, SlalomPlannedPathViolatesOnHalfMetreCellsButNotOnFiveMetreCells) {
  // Identical layout in cells: five 1-cell walls 3 cells apart, gaps alternating top/bottom, so the planned path
  // must hairpin between walls. Legs between the two 90-degree corners are 3 cells long: 1.5 m at 0.5 m cells
  // (too short for a 1 m fillet -> reported) and 15 m at 5 m cells (fits). The geometry, not the planner, decides.
  for (double cell : {5.0, 0.5}) {
    HeightGrid g(40, 40, cell);
    std::vector<std::uint8_t> keep(1600, 0);
    for (int i = 0; i < 5; ++i)
      for (int y = 0; y < 40; ++y) {
        const bool gap = (i % 2 == 0) ? (y >= 38) : (y <= 1);
        if (!gap) keep[g.idx(8 + 3 * i, y)] = 1;
      }
    DemEnvironment env(g, TraverseConfig::fastest(), keep);
    SearchWorkspace ws(1u << 20);
    auto r = planSpaceTime(env, 2, 20, 28, 20, ws);
    ASSERT_EQ(r.status, SearchStatus::Found);
    auto s = smoothPath(pathToMetres(g, r.path), 1.0, 0.05);
    std::printf("cell=%.1f m: %d corners, %zu curvature violations, max curvature %.2f /m\n", cell, s.corners,
                s.violations.size(), s.max_curvature);
    RecordProperty(cell == 5.0 ? "violations_cell_5m" : "violations_cell_0p5m", int(s.violations.size()));
    if (cell == 5.0) {
      EXPECT_TRUE(s.violations.empty());
      EXPECT_LE(s.max_curvature, 1.0 + 1e-9);
    } else {
      EXPECT_GE(s.violations.size(), 1u);
      EXPECT_GT(s.max_curvature, 1.0);
    }
    for (auto& v : s.violations) {
      EXPECT_GT(v.curvature, 1.0);
      EXPECT_LT(v.available_tangent_m, v.needed_tangent_m);
    }
  }
}

TEST(Smoothing, ReversalCuspIsReportedAndTerminates) {
  // Regression: a 180-degree reversal used to produce an unbounded fillet tangent and an effectively endless loop.
  auto s = smoothPath({{0, 0}, {5, 0}, {2, 0}}, 1.0, 0.1);
  ASSERT_EQ(s.violations.size(), 1u);
  EXPECT_GT(s.violations[0].curvature, 100.0);
  EXPECT_LT(s.pts.size(), 1000u);
  EXPECT_TRUE(std::isfinite(s.length_m));
  EXPECT_LT(s.length_m, 20.0);
}
