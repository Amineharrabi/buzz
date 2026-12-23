#include <gtest/gtest.h>

#include "buzz/openings.hpp"
#include "buzz/planner.hpp"
#include "world_fixture.hpp"

using buzz::Vec3;
using buzz::VoxelMap;

namespace {

VoxelMap seen_rooms() {
  VoxelMap map;
  for (int i = 0; i < 3; ++i) {
    buzz::testing::look_around(map, buzz::testing::two_rooms(), {-2.0, 1.5, 1.2});
    buzz::testing::look_around(map, buzz::testing::two_rooms(), {2.0, 1.0, 1.2});
  }
  return map;
}

}  // namespace

TEST(Openings, FindsTheDoorAndItsDirection) {
  const VoxelMap map = seen_rooms();
  const auto door = buzz::opening_at(map, {0.0, 1.35, 1.2});
  ASSERT_TRUE(door);
  EXPECT_NEAR(std::abs(door->normal.x), 1.0, 0.01);
  EXPECT_NEAR(door->centre.y, 1.5, 0.1);
  EXPECT_NEAR(door->width, 0.95, 0.15);
}

TEST(Openings, OpenSpaceAndWallsAreNotOpenings) {
  const VoxelMap map = seen_rooms();
  EXPECT_FALSE(buzz::opening_at(map, {-2.0, 0.0, 1.2}));
  EXPECT_FALSE(buzz::opening_at(map, {-0.5, -1.0, 1.2}));
  EXPECT_FALSE(buzz::opening_at(map, {-3.7, -2.7, 1.2}));
}

TEST(Openings, ACorridorIsNotAnOpening) {
  VoxelMap map;
  for (int i = 0; i < 3; ++i) buzz::testing::look_around(map, {{{-3, -0.7, 0}, {3, -0.5, 2.6}}, {{-3, 0.5, 0}, {3, 0.7, 2.6}}}, {0.0, 0.0, 1.2});
  EXPECT_FALSE(buzz::opening_at(map, {0.0, 0.0, 1.2}));
}

TEST(Openings, NeverBacksUpWhenAlreadyCloseToTheDoor) {
  const VoxelMap map = seen_rooms();
  buzz::Planner planner;
  std::vector<Vec3> path;
  const Vec3 start{-0.5, 1.2, 1.2};
  ASSERT_EQ(planner.plan(map, start, {1.5, 1.5, 1.2}, path), buzz::PlanResult::kFound);
  for (const Vec3& p : path) EXPECT_GT(p.x, start.x - 0.12);
}

TEST(Openings, PathsCrossTheDoorSquarely) {
  const VoxelMap map = seen_rooms();
  buzz::Planner planner;
  std::vector<Vec3> path;
  ASSERT_EQ(planner.plan(map, {-1.2, -2.0, 1.2}, {1.2, -2.0, 1.2}, path), buzz::PlanResult::kFound);
  bool crossed = false;
  for (std::size_t i = 1; i < path.size(); ++i) {
    const Vec3 &a = path[i - 1], &b = path[i];
    if (a.x > 0.0 || b.x <= 0.0) continue;
    crossed = true;
    EXPECT_LT(std::abs(std::atan2(b.y - a.y, b.x - a.x)), 0.18);  // glass answers within 0.21 rad
    EXPECT_LT(a.x, -0.45);                                        // and is seen before the drone is close
  }
  EXPECT_TRUE(crossed);
}
