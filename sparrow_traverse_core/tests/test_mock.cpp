// Verifies the Space-Time A* machinery against MockEnvironment (hand-computable expectations).
#include <gtest/gtest.h>
#include "sparrow_traverse/mock_environment.hpp"

using namespace sparrow;

TEST(MockSearch, StraightCorridorCost) {
  MockEnvironment env(5, 1, 50);
  SearchWorkspace ws(10000);
  auto r = planSpaceTime(env, 0, 0, 4, 0, ws);
  ASSERT_EQ(r.status, SearchStatus::Found);
  EXPECT_DOUBLE_EQ(r.cost, 4.0);
  EXPECT_EQ(r.path.size(), 5u);
}

TEST(MockSearch, WaitsForMovingObstacle) {
  // Cell (2,0) is occupied for slots 1,2,3. The rover reaches (1,0) at t=1 and must wait 2 slots.
  MockEnvironment env(5, 1, 50);
  env.blockWindow(2, 0, 1, 4);
  SearchWorkspace ws(10000);
  auto r = planSpaceTime(env, 0, 0, 4, 0, ws);
  ASSERT_EQ(r.status, SearchStatus::Found);
  EXPECT_DOUBLE_EQ(r.cost, 6.0);  // 4 moves + 2 waits
  int waits = 0;
  for (auto& n : r.path) waits += n.wait ? 1 : 0;
  EXPECT_EQ(waits, 2);
  for (auto& n : r.path) EXPECT_FALSE(n.s.x == 2 && n.s.y == 0 && n.s.t >= 1 && n.s.t < 4);
}

TEST(MockSearch, AstarEqualsDijkstraWithObstacles) {
  MockEnvironment env(12, 12, 200);
  for (int y = 0; y < 10; ++y) env.block(5, y);          // wall with a gap at y=10,11
  env.blockWindow(5, 10, 3, 9);
  SearchWorkspace ws(200000);
  SearchOptions dij; dij.use_heuristic = false;
  auto a = planSpaceTime(env, 0, 0, 11, 0, ws);
  auto d = planSpaceTime(env, 0, 0, 11, 0, ws, dij);
  ASSERT_EQ(a.status, SearchStatus::Found);
  ASSERT_EQ(d.status, SearchStatus::Found);
  EXPECT_DOUBLE_EQ(a.cost, d.cost);
  EXPECT_LE(a.expanded, d.expanded);
}

TEST(MockSearch, SealedReturnsNoRoute) {
  MockEnvironment env(5, 3, 50);
  for (int y = 0; y < 3; ++y) env.block(2, y);
  SearchWorkspace ws(10000);
  auto r = planSpaceTime(env, 0, 0, 4, 0, ws);
  EXPECT_EQ(r.status, SearchStatus::NoRoute);
  EXPECT_TRUE(r.path.empty());
}

TEST(MockSearch, InvalidStartAndGoal) {
  MockEnvironment env(5, 1, 50);
  env.block(0, 0);
  env.block(4, 0);
  SearchWorkspace ws(1000);
  EXPECT_EQ(planSpaceTime(env, 0, 0, 3, 0, ws).status, SearchStatus::InvalidStart);
  EXPECT_EQ(planSpaceTime(env, 1, 0, 4, 0, ws).status, SearchStatus::InvalidGoal);
}

TEST(MockSearch, HorizonLimitsSearch) {
  MockEnvironment env(10, 1, 5);  // only 5 slots: goal 9 cells away is unreachable
  SearchWorkspace ws(10000);
  EXPECT_EQ(planSpaceTime(env, 0, 0, 9, 0, ws).status, SearchStatus::NoRoute);
}

TEST(MockSearch, NodeLimitIsReportedNotCrashed) {
  MockEnvironment env(30, 30, 200);
  SearchWorkspace ws(50);
  auto r = planSpaceTime(env, 0, 0, 29, 29, ws);
  EXPECT_EQ(r.status, SearchStatus::NodeLimit);
}

TEST(MockSearch, BatteryHardFloorForcesChargerDetour) {
  // 5x2. Direct row 0 drains 3/move: 4 moves from 10 would end at -2 < floor 0 -> infeasible.
  // The charger at (2,1) (+8) makes a detour through it feasible. Both optimal routes cost 6.
  MockEnvironment env(5, 2, 100, /*allow_wait=*/false);
  env.enableBattery(10.0, 0.0, 3.0, 0.0);
  env.charger(2, 1, 8.0);
  SearchWorkspace ws(100000);
  auto r = planSpaceTime(env, 0, 0, 4, 0, ws);
  ASSERT_EQ(r.status, SearchStatus::Found);
  EXPECT_DOUBLE_EQ(r.cost, 6.0);
  bool charged = false;
  for (auto& n : r.path) {
    EXPECT_GE(n.battery, 0.0);
    charged |= (n.s.x == 2 && n.s.y == 1);
  }
  EXPECT_TRUE(charged);
}

TEST(MockSearch, BatteryTooSmallIsNoRoute) {
  MockEnvironment env(5, 1, 100, false);
  env.enableBattery(5.0, 0.0, 3.0, 0.0);  // 4 moves needed, only 1 affordable
  SearchWorkspace ws(10000);
  EXPECT_EQ(planSpaceTime(env, 0, 0, 4, 0, ws).status, SearchStatus::NoRoute);
}

TEST(MockSearch, ParetoLabelKeepsHigherBatteryAlternative) {
  // Two ways to reach (2,0): cheap-but-drained vs. longer-with-charge. The goal needs the charged label.
  // Row 0: (0,0)->(1,0)->(2,0)->(3,0)->(4,0).  Drain 3/move, init 10, floor 0 -> direct fails at move 4.
  // Row 1 has a charger at (1,1)  (+10). Route (0,0)->(0,1)? Not needed: just assert A*==Dijkstra on this graph.
  MockEnvironment env(5, 2, 100, false);
  env.enableBattery(10.0, 0.0, 3.0, 0.0);
  env.charger(1, 1, 10.0);
  SearchWorkspace ws(100000);
  SearchOptions dij; dij.use_heuristic = false;
  auto a = planSpaceTime(env, 0, 0, 4, 0, ws);
  auto d = planSpaceTime(env, 0, 0, 4, 0, ws, dij);
  ASSERT_EQ(a.status, SearchStatus::Found);
  EXPECT_DOUBLE_EQ(a.cost, d.cost);
}

TEST(MockSearch, Deterministic) {
  MockEnvironment env(10, 10, 100);
  env.blockWindow(4, 4, 2, 6);
  SearchWorkspace ws(100000);
  auto a = planSpaceTime(env, 0, 0, 9, 9, ws);
  auto b = planSpaceTime(env, 0, 0, 9, 9, ws);  // workspace reuse
  ASSERT_EQ(a.path.size(), b.path.size());
  for (std::size_t i = 0; i < a.path.size(); ++i) {
    EXPECT_EQ(a.path[i].s.x, b.path[i].s.x);
    EXPECT_EQ(a.path[i].s.y, b.path[i].s.y);
    EXPECT_EQ(a.path[i].s.t, b.path[i].s.t);
  }
  EXPECT_EQ(a.expanded, b.expanded);
}

// The workspace starts small and doubles on demand up to the ceiling: results must be identical to a pre-sized one,
// including through several table re-slots (initial 4 labels, hundreds of thousands later), with battery + time.
TEST(MockSearch, GrowingWorkspaceGivesIdenticalResults) {
  MockEnvironment env(40, 40, 120);
  env.enableBattery(500.0, 0.0, 1.0, 0.0);
  SearchWorkspace big(1u << 22, 1u << 22);
  SearchWorkspace grow(1u << 22, 4);
  auto a = planSpaceTime(env, 0, 0, 39, 39, big);
  auto b = planSpaceTime(env, 0, 0, 39, 39, grow);
  ASSERT_EQ(a.status, SearchStatus::Found);
  ASSERT_EQ(b.status, SearchStatus::Found);
  EXPECT_EQ(a.cost, b.cost);
  EXPECT_EQ(a.expanded, b.expanded);
  EXPECT_EQ(a.generated, b.generated);
  EXPECT_EQ(a.nodes_used, b.nodes_used);
  ASSERT_EQ(a.path.size(), b.path.size());
  for (std::size_t i = 0; i < a.path.size(); ++i) { EXPECT_EQ(a.path[i].s.x, b.path[i].s.x); EXPECT_EQ(a.path[i].s.y, b.path[i].s.y); EXPECT_EQ(a.path[i].s.t, b.path[i].s.t); }
  EXPECT_GT(a.nodes_used, std::size_t(100));  // it really did grow many doublings past its initial 4
  // and the hard ceiling still holds while growing
  SearchWorkspace capped(50, 4);
  EXPECT_EQ(planSpaceTime(env, 0, 0, 39, 39, capped).status, SearchStatus::NodeLimit);
}
