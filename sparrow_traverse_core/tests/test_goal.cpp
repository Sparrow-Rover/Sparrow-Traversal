// Tests for the transport-agnostic TraverseGoal (step 6): validation, JSON round trip, mapping to a plan request.
#include <gtest/gtest.h>
#include <limits>
#include "sparrow_traverse/terrain_gen.hpp"
#include "sparrow_traverse/traverse_goal.hpp"

using namespace sparrow;

TEST(Goal, DefaultsAreValid) {
  TraverseGoal g;
  g.x = 10; g.y = 20;
  EXPECT_EQ(validate(g), GoalError::None);
}

TEST(Goal, ValidationRejectsBadFrameNonFiniteAndBadTolerance) {
  TraverseGoal g;
  g.frame_id = "odom";
  EXPECT_EQ(validate(g), GoalError::BadFrame);
  g.frame_id = "map";
  g.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(validate(g), GoalError::NotFinite);
  g.x = 0; g.y = std::numeric_limits<double>::infinity();
  EXPECT_EQ(validate(g), GoalError::NotFinite);
  g.y = 0;
  for (double t : {0.0, -1.0, 1e9, std::numeric_limits<double>::quiet_NaN()}) {
    g.tolerance_m = t;
    EXPECT_EQ(validate(g), GoalError::BadTolerance) << t;
  }
}

TEST(Goal, JsonRoundTripIsExact) {
  TraverseGoal g;
  g.x = 123.456789012345; g.y = -7.25; g.tolerance_m = 0.75; g.mode = Mode::Safest; g.sunlight_only = true;
  TraverseGoal back;
  ASSERT_EQ(fromJson(toJson(g), back), GoalError::None) << toJson(g);
  EXPECT_EQ(back.frame_id, g.frame_id);
  EXPECT_EQ(back.x, g.x);
  EXPECT_EQ(back.y, g.y);
  EXPECT_EQ(back.tolerance_m, g.tolerance_m);
  EXPECT_EQ(back.mode, Mode::Safest);
  EXPECT_TRUE(back.sunlight_only);
}

TEST(Goal, JsonDefaultsAndUnknownKeys) {
  TraverseGoal g;
  ASSERT_EQ(fromJson(R"({ "x": 5, "y": 6, "note": "ignored", "extra": true })", g), GoalError::None);
  EXPECT_EQ(g.x, 5.0);
  EXPECT_EQ(g.y, 6.0);
  EXPECT_EQ(g.mode, Mode::Fastest);
  EXPECT_FALSE(g.sunlight_only);
  EXPECT_EQ(g.frame_id, "map");
  EXPECT_DOUBLE_EQ(g.tolerance_m, TraverseGoal{}.tolerance_m);
}

TEST(Goal, JsonMissingPositionIsAnErrorNotOrigin) {
  TraverseGoal g;
  g.x = 99; g.y = 99;
  EXPECT_EQ(fromJson(R"({"x": 5})", g), GoalError::ParseError);
  EXPECT_EQ(fromJson(R"({"y": 5})", g), GoalError::ParseError);
  EXPECT_EQ(fromJson("{}", g), GoalError::ParseError);
  EXPECT_EQ(g.x, 99.0);  // output untouched on error
}

TEST(Goal, JsonRejectsMalformedAndWrongTypes) {
  TraverseGoal g;
  for (const char* bad : {"", "x", "[1,2]", "{\"x\":1,\"y\":2", "{\"x\":1,\"y\":2} junk", "{\"x\":\"1\",\"y\":2}",
                          "{\"x\":1,\"y\":2,\"sunlight_only\":1}", "{\"x\":1,\"y\":2,\"mode\":3}", "{\"x\":1 \"y\":2}",
                          "{x:1,y:2}", "{\"x\":1,\"y\":2,}"})
    EXPECT_EQ(fromJson(bad, g), GoalError::ParseError) << bad;
  EXPECT_EQ(fromJson(R"({"x":1,"y":2,"mode":"turbo"})", g), GoalError::BadMode);
  EXPECT_EQ(fromJson(R"({"x":1,"y":2,"frame_id":"odom"})", g), GoalError::BadFrame);
  EXPECT_EQ(fromJson(R"({"x":1,"y":2,"tolerance_m":0})", g), GoalError::BadTolerance);
}

TEST(Goal, MapsToPlannerRequestAndPlans) {
  TerrainParams p;
  p.w = p.h = 32; p.cell = 5.0; p.seed = 21; p.noise_amp_m = 1.0; p.ridge = false; p.n_craters = 0;
  TraversePlanner planner(generateTerrain(p));
  TraverseGoal g;
  ASSERT_EQ(fromJson(R"({"x":120,"y":110,"mode":"safest","tolerance_m":2})", g), GoalError::None);
  const TraverseRequest r = toRequest(g, 20, 20, 250.0);
  EXPECT_EQ(r.goal_x, 120.0);
  EXPECT_EQ(r.mode, Mode::Safest);
  EXPECT_EQ(r.battery_wh, 250.0);
  const TraverseResponse resp = planner.plan(r);
  EXPECT_TRUE(resp.ok()) << toString(resp.reject) << ": " << resp.message;
  // A goal outside the grid still comes back as a planner reject, not a goal-validation error.
  TraverseGoal off;
  ASSERT_EQ(fromJson(R"({"x":99999,"y":0})", off), GoalError::None);
  EXPECT_EQ(planner.plan(toRequest(off, 20, 20)).reject, Reject::OutsideGrid);
}
