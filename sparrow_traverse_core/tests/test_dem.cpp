// Tests for the DEM cost model + space-time search. Terrain is synthetic and deterministic.
#include <gtest/gtest.h>
#include <cmath>
#include <set>
#include "sparrow_traverse/dem_environment.hpp"
#include "sparrow_traverse/mock_environment.hpp"
#include "sparrow_traverse/static_search.hpp"
#include "sparrow_traverse/terrain_gen.hpp"

using namespace sparrow;

namespace {
constexpr double kRad2Deg = 57.295779513082320876798;

HeightGrid makeTerrain(int n, std::uint64_t seed, double noise = 14.0) {
  TerrainParams p;
  p.w = p.h = n;
  p.seed = seed;
  p.noise_amp_m = noise;
  return generateTerrain(p);
}

// Ridge-free, gently shadowed terrain for sunlight tests (the 60 m ridge shadows most of the map at low sun).
HeightGrid makeSunTerrain(int n, std::uint64_t seed) {
  TerrainParams p;
  p.w = p.h = n;
  p.seed = seed;
  p.noise_amp_m = 6.0;
  p.ridge = false;
  p.n_craters = 4;
  return generateTerrain(p);
}

std::vector<std::uint8_t> randomKeepout(const HeightGrid& g, std::uint64_t seed, int blobs) {
  std::vector<std::uint8_t> k(std::size_t(g.w) * g.h, 0);
  Rng r(seed);
  for (int b = 0; b < blobs; ++b) {
    const int cx = r.range(0, g.w - 1), cy = r.range(0, g.h - 1), rad = r.range(1, 4);
    for (int y = std::max(0, cy - rad); y <= std::min(g.h - 1, cy + rad); ++y)
      for (int x = std::max(0, cx - rad); x <= std::min(g.w - 1, cx + rad); ++x) k[g.idx(x, y)] = 1;
  }
  return k;
}

struct Pair { int sx, sy, gx, gy; };
std::vector<Pair> randomPairs(const IEnvironment& env, std::uint64_t seed, int n, int min_sep) {
  Rng r(seed);
  std::vector<Pair> out;
  while (int(out.size()) < n) {
    Pair p{r.range(0, env.width() - 1), r.range(0, env.height() - 1), r.range(0, env.width() - 1), r.range(0, env.height() - 1)};
    if (!env.cellFree(p.sx, p.sy) || !env.cellFree(p.gx, p.gy)) continue;
    if (std::hypot(p.sx - p.gx, p.sy - p.gy) < min_sep) continue;
    out.push_back(p);
  }
  return out;
}

TraverseConfig sunConfig(TraverseConfig c) {
  c.sun.enabled = true;
  c.sun.elevation_deg = 5.0;
  return c;
}
}  // namespace

// ---------------------------------------------------------------- terrain generator
TEST(Terrain, DeterministicAndSeedSensitive) {
  auto a = makeTerrain(48, 5), b = makeTerrain(48, 5), c = makeTerrain(48, 6);
  EXPECT_EQ(a.z, b.z);
  EXPECT_NE(a.z, c.z);
}

// ---------------------------------------------------------------- speed model
TEST(CostModel, SpeedCurve) {
  auto g = makeTerrain(16, 1);
  DemEnvironment env(g, TraverseConfig::fastest());
  const double v0 = 3.0;
  EXPECT_DOUBLE_EQ(env.speedAt(0.0), v0);
  EXPECT_NEAR(env.speedAt(25.0), v0 * 0.4, 1e-12);          // 1 - 0.6
  EXPECT_NEAR(env.speedAt(12.5), v0 * 0.7, 1e-12);
  EXPECT_NEAR(env.speedAt(60.0), v0 * 0.3, 1e-12);          // floor at 0.3 (1-0.6*60/25 < 0.3)
  EXPECT_NEAR(env.speedAt(-25.0), v0 * 1.1, 1e-12);
  EXPECT_NEAR(env.speedAt(-50.0), v0 * 1.1, 1e-12);         // saturates
  EXPECT_NEAR(env.speedAt(-12.5), v0 * 1.05, 1e-12);
}

TEST(CostModel, FlatGroundEdgeCostIsTimeAndSafestMatchesWhenFlat) {
  HeightGrid g(8, 8, 5.0);  // flat
  DemEnvironment fast(g, TraverseConfig::fastest()), safe(g, TraverseConfig::safest());
  EdgeMetrics a, b;
  ASSERT_TRUE(fast.evaluateEdge(2, 2, 1, 0, a));
  ASSERT_TRUE(safe.evaluateEdge(2, 2, 1, 0, b));
  EXPECT_NEAR(a.cost, 5.0 / 3.0, 1e-12);
  EXPECT_NEAR(b.cost, a.cost, 1e-12);  // q = 0 on flat ground
  ASSERT_TRUE(fast.evaluateEdge(2, 2, 2, 1, a));
  EXPECT_NEAR(a.len, 5.0 * std::sqrt(5.0), 1e-12);
}

TEST(CostModel, SafestPenalisesSlopeFastestDoesNot) {
  HeightGrid g(8, 8, 1.0);
  for (int y = 0; y < 8; ++y) for (int x = 0; x < 8; ++x) g.z[g.idx(x, y)] = float(0.2 * x);  // ~11.3 deg uphill in +x
  auto fc = TraverseConfig::fastest(), sc = TraverseConfig::safest();
  sc.slope = {16.0, 12.0};
  DemEnvironment fast(g, fc), safe(g, sc);
  EdgeMetrics a, b;
  ASSERT_TRUE(fast.evaluateEdge(2, 3, 1, 0, a));
  ASSERT_TRUE(safe.evaluateEdge(2, 3, 1, 0, b));
  EXPECT_NEAR(a.cost, a.time_s, 1e-12);          // k = 0
  EXPECT_GT(b.cost, b.time_s);                   // k = 4 raises cost
  const double q = std::max(11.3099, 0.7 * 11.3099) / 25.0;
  EXPECT_NEAR(b.cost, b.time_s * (1 + 4 * q * q), 5e-3);
}

// ---------------------------------------------------------------- edge geometry
TEST(EdgeGeometry, SlopeLimitBlocksAndCrossSlopeBlocks) {
  HeightGrid g(8, 8, 1.0);
  for (int y = 0; y < 8; ++y) for (int x = 0; x < 8; ++x) g.z[g.idx(x, y)] = float(1.0 * y);  // 45 deg in +y
  DemEnvironment env(g, TraverseConfig::fastest());
  EdgeMetrics m;
  EXPECT_FALSE(env.evaluateEdge(3, 3, 0, 1, m));   // 45 deg climb > 25
  EXPECT_FALSE(env.evaluateEdge(3, 3, 1, 0, m));   // flat along-track, 45 deg cross-slope > 25
  EXPECT_FALSE(env.evaluateEdge(3, 3, 0, -1, m));  // 45 deg descent also blocked (|s|)
}

TEST(EdgeGeometry, BlockedCornerCutAndKnightIntermediates) {
  HeightGrid g(8, 8, 1.0);
  std::vector<std::uint8_t> keep(64, 0);
  keep[g.idx(3, 2)] = 1;  // east neighbour of (2,2)
  DemEnvironment env(g, TraverseConfig::fastest(), keep);
  EdgeMetrics m;
  EXPECT_FALSE(env.evaluateEdge(2, 2, 1, 1, m));   // diagonal (2,2)->(3,3) cuts corner (3,2)
  EXPECT_TRUE(env.evaluateEdge(2, 2, 0, 1, m));    // straight north is fine
  EXPECT_FALSE(env.evaluateEdge(2, 2, 2, 1, m));   // knight east: intermediate (3,2) blocked
  // knight (1,2) from (2,2): intermediates are (2,3) and (3,3) -> free
  EXPECT_TRUE(env.evaluateEdge(2, 2, 1, 2, m));
  keep[g.idx(3, 3)] = 1;
  DemEnvironment env2(g, TraverseConfig::fastest(), keep);
  EXPECT_FALSE(env2.evaluateEdge(2, 2, 1, 2, m));  // intermediate (3,3) now blocked
}

TEST(EdgeGeometry, KnightMidSampleCatchesHumpTheEndpointsMiss) {
  // Endpoints at equal height but a bump in the middle: end-to-end slope is 0, mid sample is steep.
  HeightGrid g(8, 8, 1.0);
  g.z[g.idx(3, 2)] = 6.f;
  g.z[g.idx(3, 3)] = 6.f;  // the two cells the (2,1) segment passes between: midpoint (3,2.5) = 6
  DemEnvironment env(g, TraverseConfig::fastest());
  EdgeMetrics m;
  EXPECT_FALSE(env.evaluateEdge(2, 2, 2, 1, m));  // ends at (4,3) z=0, start z=0, mid z=6
}

TEST(Heuristic, ConsistentAndAdmissible) {
  auto g = makeTerrain(40, 3);
  for (auto cfg : {TraverseConfig::fastest(), TraverseConfig::safest()}) {
    DemEnvironment env(g, cfg);
    std::vector<Edge> edges;
    const int gx = 31, gy = 7;
    for (int y = 0; y < g.h; ++y)
      for (int x = 0; x < g.w; ++x) {
        env.expand({x, y, 0}, 0.0, edges);
        for (const Edge& e : edges)
          EXPECT_LE(env.heuristic(x, y, gx, gy), e.cost + env.heuristic(e.to.x, e.to.y, gx, gy) + 1e-9);
      }
  }
}

// ---------------------------------------------------------------- A* == Dijkstra (static)
class AstarVsDijkstra : public ::testing::TestWithParam<int> {};

TEST_P(AstarVsDijkstra, EqualCostOnRandomPairs) {
  const bool safest = GetParam() == 1;
  auto g = makeTerrain(56, 11 + std::uint64_t(GetParam()));
  auto cfg = safest ? TraverseConfig::safest() : TraverseConfig::fastest();
  DemEnvironment env(g, cfg, randomKeepout(g, 99, 5));
  SearchWorkspace ws(1u << 20);
  SearchOptions dij;
  dij.use_heuristic = false;
  int found = 0, expandedAstar = 0, expandedDij = 0;
  for (const Pair& p : randomPairs(env, 42, 40, 12)) {
    auto a = planSpaceTime(env, p.sx, p.sy, p.gx, p.gy, ws);
    auto d = planSpaceTime(env, p.sx, p.sy, p.gx, p.gy, ws, dij);
    auto sa = staticAStar(env, p.sx, p.sy, p.gx, p.gy);
    auto sd = staticDijkstra(env, p.sx, p.sy, p.gx, p.gy);
    ASSERT_EQ(a.status == SearchStatus::Found, d.status == SearchStatus::Found);
    ASSERT_EQ(a.status == SearchStatus::Found, sa.found);
    ASSERT_EQ(sa.found, sd.found);
    if (a.status != SearchStatus::Found) continue;
    ++found;
    EXPECT_NEAR(a.cost, d.cost, 1e-9);
    EXPECT_NEAR(a.cost, sa.cost, 1e-9);
    EXPECT_NEAR(a.cost, sd.cost, 1e-9);
    expandedAstar += int(a.expanded);
    expandedDij += int(d.expanded);
  }
  EXPECT_GT(found, 15) << "too few routable pairs to be a meaningful test";
  EXPECT_LT(expandedAstar, expandedDij);  // heuristic actually prunes
  RecordProperty("pairs_found", found);
}
INSTANTIATE_TEST_SUITE_P(Modes, AstarVsDijkstra, ::testing::Values(0, 1));

TEST(PathAccounting, ReportedCostEqualsSumOfEdgeCosts) {
  auto g = makeTerrain(48, 4);
  DemEnvironment env(g, TraverseConfig::safest());
  SearchWorkspace ws(1u << 20);
  int checked = 0;
  for (const Pair& p : randomPairs(env, 7, 20, 10)) {
    auto r = planSpaceTime(env, p.sx, p.sy, p.gx, p.gy, ws);
    if (r.status != SearchStatus::Found) continue;
    double sum = 0;
    for (std::size_t i = 1; i < r.path.size(); ++i) {
      EdgeMetrics m;
      ASSERT_TRUE(env.evaluateEdge(r.path[i - 1].s.x, r.path[i - 1].s.y, r.path[i].s.x - r.path[i - 1].s.x,
                                   r.path[i].s.y - r.path[i - 1].s.y, m));
      sum += m.cost;
    }
    EXPECT_NEAR(sum, r.cost, 1e-9);
    ++checked;
  }
  EXPECT_GT(checked, 5);
}

// ---------------------------------------------------------------- hard constraints
TEST(HardConstraints, SlopeLimitsNeverViolatedFromRawHeights) {
  auto g = makeTerrain(56, 21);
  for (auto cfg : {TraverseConfig::fastest(), TraverseConfig::safest()}) {
    DemEnvironment env(g, cfg);
    SearchWorkspace ws(1u << 20);
    int checked = 0;
    for (const Pair& p : randomPairs(env, 5, 25, 12)) {
      auto r = planSpaceTime(env, p.sx, p.sy, p.gx, p.gy, ws);
      if (r.status != SearchStatus::Found) continue;
      ++checked;
      for (std::size_t i = 1; i < r.path.size(); ++i) {
        const auto& a = r.path[i - 1].s;
        const auto& b = r.path[i].s;
        const double len = g.cell * std::hypot(double(b.x - a.x), double(b.y - a.y));
        const double s = std::fabs(std::atan2(g.at(b.x, b.y) - g.at(a.x, a.y), len)) * kRad2Deg;  // independent of the env
        EXPECT_LE(s, cfg.slope.climb_deg + 1e-9);
        EdgeMetrics m;
        ASSERT_TRUE(env.evaluateEdge(a.x, a.y, b.x - a.x, b.y - a.y, m));
        EXPECT_LE(m.max_abs_slope_deg, cfg.slope.climb_deg);
        EXPECT_LE(m.cross_deg, cfg.slope.cross_deg);
      }
    }
    EXPECT_GT(checked, 5);
  }
}

TEST(HardConstraints, SafestIsNeverSteeperThanItsLimitsAndFastestMayExceedThem) {
  auto g = makeTerrain(56, 21);
  DemEnvironment fast(g, TraverseConfig::fastest()), safe(g, TraverseConfig::safest());
  SearchWorkspace ws(1u << 20);
  double worstSafe = 0, worstFast = 0;
  for (const Pair& p : randomPairs(fast, 5, 25, 12)) {
    for (int mode = 0; mode < 2; ++mode) {
      const DemEnvironment& e = mode ? safe : fast;
      auto r = planSpaceTime(e, p.sx, p.sy, p.gx, p.gy, ws);
      if (r.status != SearchStatus::Found) continue;
      for (std::size_t i = 1; i < r.path.size(); ++i) {
        EdgeMetrics m;
        e.evaluateEdge(r.path[i - 1].s.x, r.path[i - 1].s.y, r.path[i].s.x - r.path[i - 1].s.x, r.path[i].s.y - r.path[i - 1].s.y, m);
        (mode ? worstSafe : worstFast) = std::max(mode ? worstSafe : worstFast, m.max_abs_slope_deg);
      }
    }
  }
  EXPECT_LE(worstSafe, 16.0);
  RecordProperty("worst_slope_safest_deg", std::to_string(worstSafe));
  RecordProperty("worst_slope_fastest_deg", std::to_string(worstFast));
}

TEST(HardConstraints, KeepOutRespectedIncludingCornersAndKnightIntermediates) {
  auto g = makeTerrain(56, 8, 6.0);
  auto keep = randomKeepout(g, 1234, 14);
  DemEnvironment env(g, TraverseConfig::fastest(), keep);
  SearchWorkspace ws(1u << 20);
  int checked = 0;
  for (const Pair& p : randomPairs(env, 77, 30, 10)) {
    auto r = planSpaceTime(env, p.sx, p.sy, p.gx, p.gy, ws);
    if (r.status != SearchStatus::Found) continue;
    ++checked;
    for (std::size_t i = 0; i < r.path.size(); ++i) {
      EXPECT_EQ(keep[g.idx(r.path[i].s.x, r.path[i].s.y)], 0);
      if (i == 0) continue;
      const auto& a = r.path[i - 1].s;
      const auto& b = r.path[i].s;
      const int dx = b.x - a.x, dy = b.y - a.y;
      if (std::abs(dx) == 1 && std::abs(dy) == 1) {
        EXPECT_EQ(keep[g.idx(a.x + dx, a.y)], 0);
        EXPECT_EQ(keep[g.idx(a.x, a.y + dy)], 0);
      }
      if (std::abs(dx) == 2) {
        EXPECT_EQ(keep[g.idx(a.x + dx / 2, a.y)], 0);
        EXPECT_EQ(keep[g.idx(a.x + dx / 2, a.y + dy)], 0);
      }
      if (std::abs(dy) == 2) {
        EXPECT_EQ(keep[g.idx(a.x, a.y + dy / 2)], 0);
        EXPECT_EQ(keep[g.idx(a.x + dx, a.y + dy / 2)], 0);
      }
    }
  }
  EXPECT_GT(checked, 5);
}

TEST(HardConstraints, SealedByKeepOutWallReturnsNoRoute) {
  HeightGrid g(30, 30, 5.0);
  std::vector<std::uint8_t> keep(900, 0);
  for (int y = 0; y < 30; ++y) keep[g.idx(15, y)] = 1;
  DemEnvironment env(g, TraverseConfig::fastest(), keep);
  SearchWorkspace ws(1u << 20);
  auto r = planSpaceTime(env, 2, 15, 27, 15, ws);
  EXPECT_EQ(r.status, SearchStatus::NoRoute);
  // A one-cell-thick wall cannot be hopped by diagonal or knight moves (corner/intermediate checks).
  EXPECT_FALSE(staticAStar(env, 2, 15, 27, 15).found);
}

TEST(HardConstraints, SealedBySlopeWallReturnsNoRoute) {
  TerrainParams p;
  p.w = p.h = 40;
  p.noise_amp_m = 0;
  p.n_craters = 0;
  p.gap_lo = 2.0; p.gap_hi = 3.0;  // gap outside [0,1] -> the ridge is unbroken
  auto g = generateTerrain(p);
  DemEnvironment env(g, TraverseConfig::fastest());
  SearchWorkspace ws(1u << 20);
  EXPECT_EQ(planSpaceTime(env, 3, 20, 36, 20, ws).status, SearchStatus::NoRoute);
}

TEST(HardConstraints, RidgeForcesRouteThroughTheGap) {
  TerrainParams p;
  p.w = p.h = 60;
  p.noise_amp_m = 3.0;
  p.n_craters = 0;
  auto g = generateTerrain(p);
  DemEnvironment env(g, TraverseConfig::fastest());
  SearchWorkspace ws(1u << 21);
  auto r = planSpaceTime(env, 4, 8, 55, 8, ws);
  ASSERT_EQ(r.status, SearchStatus::Found);
  const int lo = int(p.gap_lo * p.h) - 2, hi = int(p.gap_hi * p.h) + 2;
  bool crossedInGap = false;
  for (auto& n : r.path)
    if (n.s.x == p.w / 2) crossedInGap = (n.s.y >= lo && n.s.y <= hi);
  EXPECT_TRUE(crossedInGap) << "path should cross the ridge column inside the gap rows [" << lo << "," << hi << "]";
}

// ---------------------------------------------------------------- sunlight
TEST(Sunlight, ShadowBehindAWallAndLitInFront) {
  HeightGrid g(40, 9, 5.0);
  for (int y = 0; y < 9; ++y) g.z[g.idx(20, y)] = 30.f;  // thin wall, sun at az 0 (+x), elevation 5 deg
  SunConfig sc;
  sc.enabled = true;
  SunlightSchedule sun(g, sc);
  EXPECT_FALSE(sun.lit(10, 4, 0));  // west of the wall: its shadow falls toward -x
  EXPECT_FALSE(sun.lit(19, 4, 0));
  EXPECT_TRUE(sun.lit(30, 4, 0));   // east of the wall: lit
  // opposite sun (k = 18 -> az 180): shadow on the east side
  const int slotOpp = 18 * sc.horizon_slots / sc.n_sun;
  EXPECT_TRUE(sun.lit(10, 4, slotOpp));
  EXPECT_FALSE(sun.lit(25, 4, slotOpp));
}

TEST(Sunlight, FlatTerrainIsFullyLit) {
  HeightGrid g(20, 20, 5.0);
  SunConfig sc;
  SunlightSchedule sun(g, sc);
  for (int k = 0; k < sc.n_sun; ++k) EXPECT_DOUBLE_EQ(sun.litFraction(k), 1.0);
}

TEST(Sunlight, EveryNodeLitOnArrivalAndWaitsOnlyOnCellsLitNextSlot) {
  auto g = makeSunTerrain(48, 13);
  auto cfg = sunConfig(TraverseConfig::fastest());
  SunlightSchedule sun(g, cfg.sun);
  DemEnvironment env(g, cfg, {}, &sun);
  SearchWorkspace ws(1u << 21);
  int found = 0, waits = 0;
  for (const Pair& p : randomPairs(env, 3, 25, 10)) {
    auto r = planSpaceTime(env, p.sx, p.sy, p.gx, p.gy, ws);
    if (r.status != SearchStatus::Found) continue;
    ++found;
    for (std::size_t i = 1; i < r.path.size(); ++i) {
      const auto& n = r.path[i];
      EXPECT_TRUE(sun.lit(n.s.x, n.s.y, n.s.t)) << "unlit on arrival at i=" << i;
      EXPECT_GT(n.s.t, r.path[i - 1].s.t);
      if (n.wait) {
        ++waits;
        EXPECT_EQ(n.s.t, r.path[i - 1].s.t + 1);
        EXPECT_EQ(n.s.x, r.path[i - 1].s.x);
        EXPECT_EQ(n.s.y, r.path[i - 1].s.y);
      }
    }
  }
  EXPECT_GT(found, 5);
  RecordProperty("waits_seen", waits);
}

TEST(Sunlight, AstarEqualsDijkstraWithTimeDimension) {
  auto g = makeSunTerrain(40, 17);
  auto cfg = sunConfig(TraverseConfig::safest());
  SunlightSchedule sun(g, cfg.sun);
  DemEnvironment env(g, cfg, {}, &sun);
  SearchWorkspace ws(1u << 21);
  SearchOptions dij;
  dij.use_heuristic = false;
  int found = 0;
  for (const Pair& p : randomPairs(env, 9, 12, 8)) {
    auto a = planSpaceTime(env, p.sx, p.sy, p.gx, p.gy, ws);
    auto d = planSpaceTime(env, p.sx, p.sy, p.gx, p.gy, ws, dij);
    ASSERT_EQ(a.status == SearchStatus::Found, d.status == SearchStatus::Found);
    if (a.status != SearchStatus::Found) continue;
    ++found;
    EXPECT_NEAR(a.cost, d.cost, 1e-9);
  }
  EXPECT_GT(found, 3);
}

// ---------------------------------------------------------------- battery
TEST(Battery, FloorNeverCrossedAndTooSmallBatteryIsNoRoute) {
  auto g = makeTerrain(48, 23, 8.0);
  auto cfg = TraverseConfig::fastest();
  cfg.battery.enabled = true;
  DemEnvironment probe(g, cfg);
  const auto pairs = randomPairs(probe, 31, 15, 20);

  PlaceholderBatteryParams big;  // plenty of energy
  PlaceholderBatteryModel bigModel(big);
  DemEnvironment envBig(g, cfg, {}, nullptr, &bigModel);
  PlaceholderBatteryParams tiny;  // 1 mWh above floor: only the very first tiny moves are affordable
  tiny.initial_wh = tiny.floor_wh + 0.001;
  PlaceholderBatteryModel tinyModel(tiny);
  DemEnvironment envTiny(g, cfg, {}, nullptr, &tinyModel);
  // Marginal: just enough for a short trip.
  PlaceholderBatteryParams mid;
  mid.initial_wh = mid.floor_wh + 1.0;
  PlaceholderBatteryModel midModel(mid);
  DemEnvironment envMid(g, cfg, {}, nullptr, &midModel);

  SearchWorkspace ws(1u << 21);
  int found = 0, tinyRejected = 0, midRejected = 0;
  for (const Pair& p : pairs) {
    auto rb = planSpaceTime(envBig, p.sx, p.sy, p.gx, p.gy, ws);
    if (rb.status == SearchStatus::Found) {
      ++found;
      for (auto& n : rb.path) EXPECT_GE(n.battery, big.floor_wh);
    }
    auto rt = planSpaceTime(envTiny, p.sx, p.sy, p.gx, p.gy, ws);
    if (rt.status == SearchStatus::NoRoute) ++tinyRejected;
    auto rm = planSpaceTime(envMid, p.sx, p.sy, p.gx, p.gy, ws);
    if (rm.status == SearchStatus::Found) {
      for (auto& n : rm.path) EXPECT_GE(n.battery, mid.floor_wh);
    } else {
      ++midRejected;
    }
  }
  EXPECT_GT(found, 5);
  EXPECT_EQ(tinyRejected, int(pairs.size()));  // every >=20-cell trip is infeasible on 1 mWh of headroom
  EXPECT_GT(midRejected, 0);                  // 1 Wh headroom rejects the long ones
}

TEST(Battery, BatteryOnPlusSunlightRespectsEverything) {
  // Small grid + expansion cap: with sunlight AND battery the exact label set is expensive (see README/benchmark).
  auto g = makeSunTerrain(14, 29);
  auto cfg = sunConfig(TraverseConfig::safest());
  cfg.battery.enabled = true;
  SunlightSchedule sun(g, cfg.sun);
  PlaceholderBatteryModel model;
  DemEnvironment env(g, cfg, {}, &sun, &model);
  SearchWorkspace ws(1u << 21);
  SearchOptions o;
  o.max_expansions = 150000;
  int found = 0;
  for (const Pair& p : randomPairs(env, 5, 10, 6)) {
    auto r = planSpaceTime(env, p.sx, p.sy, p.gx, p.gy, ws, o);
    if (r.status != SearchStatus::Found) continue;
    ++found;
    for (std::size_t i = 0; i < r.path.size(); ++i) {
      EXPECT_GE(r.path[i].battery, model.floorWh());
      EXPECT_LE(r.path[i].battery, model.capacityWh());
      if (i) EXPECT_TRUE(sun.lit(r.path[i].s.x, r.path[i].s.y, r.path[i].s.t));
    }
  }
  EXPECT_GE(found, 1);
}

TEST(Battery, DominanceEpsilonIsFasterNeverCheaperAndStillRespectsFloor) {
  // Static (no sunlight) + battery: eps prunes labels without changing the answer here.
  auto g = makeSunTerrain(24, 29);
  auto cfg = TraverseConfig::safest();
  cfg.battery.enabled = true;
  PlaceholderBatteryModel model;
  DemEnvironment env(g, cfg, {}, nullptr, &model);
  SearchWorkspace ws(1u << 21);
  SearchOptions approx;
  approx.battery_eps = 0.05;
  std::size_t exExact = 0, exApprox = 0;
  int compared = 0;
  for (const Pair& p : randomPairs(env, 5, 12, 8)) {
    auto e = planSpaceTime(env, p.sx, p.sy, p.gx, p.gy, ws);
    auto a = planSpaceTime(env, p.sx, p.sy, p.gx, p.gy, ws, approx);
    ASSERT_EQ(e.status == SearchStatus::Found, a.status == SearchStatus::Found);
    if (e.status != SearchStatus::Found) continue;
    EXPECT_GE(a.cost, e.cost - 1e-9);  // dropping labels can only lose routes, never find a cheaper one
    for (auto& n : a.path) EXPECT_GE(n.battery, model.floorWh());
    exExact += e.expanded;
    exApprox += a.expanded;
    ++compared;
  }
  EXPECT_GT(compared, 2);
  EXPECT_LE(exApprox, exExact);
  RecordProperty("expanded_exact", int(exExact));
  RecordProperty("expanded_eps", int(exApprox));
}

// ---------------------------------------------------------------- misc
TEST(Search, DeterministicAcrossRunsAndWorkspaceReuse) {
  auto g = makeTerrain(48, 33);
  DemEnvironment env(g, TraverseConfig::safest());
  SearchWorkspace ws(1u << 20);
  auto a = planSpaceTime(env, 3, 3, 44, 40, ws);
  auto b = planSpaceTime(env, 3, 3, 44, 40, ws);
  ASSERT_EQ(a.status, b.status);
  ASSERT_EQ(a.path.size(), b.path.size());
  for (std::size_t i = 0; i < a.path.size(); ++i) {
    EXPECT_EQ(a.path[i].s.x, b.path[i].s.x);
    EXPECT_EQ(a.path[i].s.y, b.path[i].s.y);
  }
  EXPECT_EQ(a.expanded, b.expanded);
}

TEST(Search, ExpansionLimitIsReported) {
  auto g = makeTerrain(48, 33);
  DemEnvironment env(g, TraverseConfig::fastest());
  SearchWorkspace ws(1u << 20);
  SearchOptions o;
  o.max_expansions = 5;
  EXPECT_EQ(planSpaceTime(env, 3, 3, 44, 40, ws, o).status, SearchStatus::ExpansionLimit);
}
