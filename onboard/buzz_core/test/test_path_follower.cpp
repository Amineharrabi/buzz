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

// 1 m/s is for corners. Whoever keeps up with a person asks for more, and on a straight way gets it.
TEST(PathFollower, FliesAsFastAsItIsAskedToOnAStraightWay) {
  PathFollower f;
  f.start({{0, 0, 1}, {6, 0, 1}}, 0.0);
  EXPECT_NEAR(fly(f, 1.3, nullptr).top_speed, 1.3, 0.02);
  f.start({{0, 0, 1}, {3, 0, 1}, {3, 3, 1}}, 0.0);
  double in_corner = 0.0;
  while (!f.arrived()) {
    f.update(kDt, f.reference().position, f.reference().yaw, 1.3, nullptr, false);
    if (buzz::norm(f.reference().position - Vec3{3, 0, 1}) < 0.03) in_corner = std::max(in_corner, buzz::norm(f.reference().velocity));
  }
  EXPECT_LT(in_corner, 0.4);
}

// A drone that follows half a second late is 0.65 m behind at 1.3 m/s, and that is no reason to wait for it.
TEST(PathFollower, LetsAFastDroneBeFurtherBehind) {
  const auto top_speed = [](double limit) {
    PathFollower f;
    f.start({{0, 0, 1}, {12, 0, 1}}, 0.0);
    std::vector<Vec3> late(static_cast<std::size_t>(0.5 / kDt), Vec3{0, 0, 1});
    double top = 0.0;
    for (std::size_t i = 0; i < 400; ++i) {
      const Vec3 drone = late[i % late.size()];
      late[i % late.size()] = f.update(kDt, drone, 0.0, limit, nullptr).position;
      if (i > 200) top = std::max(top, buzz::norm(f.reference().velocity));
    }
    return top;
  };
  EXPECT_NEAR(top_speed(1.3), 1.3, 0.02);
  EXPECT_LT(top_speed(0.8), 0.81);
}

TEST(PathFollower, DoesNotSlowDownInFrontOfAPlaceThatMovesOn) {
  PathFollower f;
  f.start({{0, 0, 1}, {4, 0, 1}}, 0.0, 0.9);
  double slowest = INFINITY;
  while (!f.arrived()) {
    f.update(kDt, f.reference().position, f.reference().yaw, 1.0, nullptr);
    if (f.remaining_m() < 0.5 && !f.arrived()) slowest = std::min(slowest, buzz::norm(f.reference().velocity));
  }
  EXPECT_GT(slowest, 0.89);
  f.update(kDt, f.reference().position, f.reference().yaw, 1.0, nullptr);
  EXPECT_LT(buzz::norm(f.reference().velocity), 1e-9);  // but it stops there
}

TEST(PathFollower, GoesOnFromWhereSomebodyElseHasMovedTheReference) {
  PathFollower f;
  f.take_over({{1, 0, 1}, {0.6, 0, 0}, 0.3});
  f.start({f.reference().position, {4, 0, 1}}, f.reference().yaw);
  f.update(kDt, f.reference().position, 0.0, 1.0, nullptr, false);
  EXPECT_GT(buzz::norm(f.reference().velocity), 0.55);
  for (int i = 0; i < 10; ++i) f.face(1.5, kDt);
  EXPECT_NEAR(f.reference().yaw, 0.3 + 1.2 * 10 * kDt, 1e-9);
}
