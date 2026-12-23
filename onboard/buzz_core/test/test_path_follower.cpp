#include <gtest/gtest.h>

#include "buzz/path_follower.hpp"
#include "world_fixture.hpp"

using buzz::PathFollower;
using buzz::Vec3;
using buzz::VoxelMap;

namespace {

constexpr double kDt = 0.02;

struct Flight {
  double seconds{0.0};
  double top_speed{0.0};
  double top_acceleration{0.0};
};

// A drone that follows the reference perfectly.
Flight fly(PathFollower& f, double limit, const VoxelMap* map, double most_s = 60.0) {
  Flight out;
  double last = 0.0;
  while (!f.arrived() && out.seconds < most_s) {
    f.update(kDt, f.reference().position, f.reference().yaw, limit, map);
    const double speed = buzz::norm(f.reference().velocity);
    out.top_speed = std::max(out.top_speed, speed);
    out.top_acceleration = std::max(out.top_acceleration, (speed - last) / kDt);
    last = speed;
    out.seconds += kDt;
  }
  return out;
}

}  // namespace

TEST(PathFollower, KnowsWhatIsLeftOfThePath) {
  buzz::PathFollower follower;
  follower.start({{0, 0, 1}, {1, 0, 1}, {1, 1, 1}}, 0.0);
  EXPECT_EQ(follower.remaining_path().size(), 3U);
  while (follower.remaining_m() > 0.9) follower.update(0.02, follower.reference().position, follower.reference().yaw, 1.0, nullptr, false);
  EXPECT_EQ(follower.remaining_path().size(), 2U);
  follower.hold({1, 1, 1}, 0.0);
  EXPECT_EQ(follower.remaining_path().size(), 1U);
}

TEST(PathFollower, ArrivesSmoothlyAndWithinLimits) {
  PathFollower f;
  f.start({{0, 0, 1}, {3, 0, 1}, {3, 2, 1}}, 0.0);
  const Flight flight = fly(f, 0.8, nullptr);
  EXPECT_TRUE(f.arrived());
  EXPECT_NEAR(f.reference().position.y, 2.0, 1e-3);
  EXPECT_LE(flight.top_speed, 0.81);
  EXPECT_NEAR(f.reference().yaw, 1.571, 0.05);  // the nose points along the last leg
}

TEST(PathFollower, SpeedsUpGently) {
  PathFollower f;
  f.start({{0, 0, 1}, {3, 0, 1}}, 0.0);
  EXPECT_LE(fly(f, 0.8, nullptr).top_acceleration, 0.9);
}

TEST(PathFollower, WaitsForTheRealNoseNotOnlyTheCommand) {
  PathFollower f;
  f.start({{0, 0, 1}, {-3, 0, 1}}, 0.0);
  for (int i = 0; i < 500; ++i) f.update(kDt, {0, 0, 1}, 0.0, 1.0, nullptr);  // a drone that never turns
  EXPECT_GT(std::abs(f.reference().yaw), 3.0);
  EXPECT_LT(buzz::norm(f.reference().position - Vec3{0, 0, 1}), 0.01);
}

TEST(PathFollower, TurnsBeforeItMoves) {
  PathFollower f;
  f.start({{0, 0, 1}, {-3, 0, 1}}, 0.0);
  for (int i = 0; i < 25; ++i) f.update(kDt, {0, 0, 1}, f.reference().yaw, 1.0, nullptr);
  EXPECT_LT(buzz::norm(f.reference().position - Vec3{0, 0, 1}), 0.01);
  EXPECT_GT(std::abs(f.reference().yaw), 0.4);
}

TEST(PathFollower, WaitsForADroneThatFallsBehind) {
  PathFollower f;
  f.start({{0, 0, 1}, {5, 0, 1}}, 0.0);
  for (int i = 0; i < 500; ++i) f.update(kDt, {0, 0, 1}, f.reference().yaw, 1.0, nullptr);
  EXPECT_LT(f.reference().position.x, 0.8);
}

TEST(PathFollower, StopsBeforeAnObstacle) {
  VoxelMap map;
  const std::vector<buzz::testing::Box> wall{{{2.0, -2, 0}, {2.2, 2, 2.6}}};
  for (int i = 0; i < 3; ++i) buzz::testing::look_around(map, wall, {0.0, 0.0, 1.05});
  PathFollower f;
  f.start({{0, 0, 1.05}, {4, 0, 1.05}}, 0.0);
  fly(f, 1.0, &map, 20.0);
  EXPECT_FALSE(f.arrived());
  EXPECT_LT(f.reference().position.x, 1.85);
  EXPECT_GT(f.reference().position.x, 1.2);
  EXPECT_TRUE(f.blocked_within(map, 1.0));
}

TEST(PathFollower, CreepsIntoSpaceItHasNotSeen) {
  VoxelMap map;  // nothing seen at all
  PathFollower f;
  f.start({{0, 0, 1}, {1, 0, 1}}, 0.0);
  EXPECT_LE(fly(f, 1.0, &map).top_speed, 0.16);
}
