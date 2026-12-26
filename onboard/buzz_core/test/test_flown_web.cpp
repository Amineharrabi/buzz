#include <gtest/gtest.h>

#include "buzz/flown_web.hpp"
#include "world_fixture.hpp"

using buzz::FlownWeb;
using buzz::Vec3;
using buzz::VoxelMap;

namespace {

void fly(FlownWeb& web, const VoxelMap& map, const Vec3& from, const Vec3& to) {
  const Vec3 way = to - from;
  const int n = static_cast<int>(buzz::norm(way) / 0.05);
  for (int i = 0; i <= n; ++i) {
    const double t = static_cast<double>(i) / n;
    web.add(from + Vec3{t * way.x, t * way.y, t * way.z}, map);
  }
}

// Out along a corridor, and back 0.8 m beside the way out.
double way_after_there_and_back(const VoxelMap& map) {
  FlownWeb web;
  fly(web, map, {0, 0, 1}, {4, 0, 1});
  fly(web, map, {4, 0, 1}, {4, 0.8, 1});
  fly(web, map, {4, 0.8, 1}, {1, 0.8, 1});
  return web.way_home_m();
}

}  // namespace

TEST(FlownWeb, StraightOutIsAsFarAsItIs) {
  VoxelMap map;
  FlownWeb web;
  fly(web, map, {0, 0, 1}, {4, 0, 1});
  EXPECT_NEAR(web.way_home_m(), 4.0, 0.05);
}

TEST(FlownWeb, JoinsPlacesThatSeeEachOther) {
  VoxelMap map;
  for (const double x : {0.0, 2.0, 4.0}) buzz::testing::look_around(map, {}, {x, 0.4, 1});
  EXPECT_LT(way_after_there_and_back(map), 2.0);
}

TEST(FlownWeb, NeverThroughAWall) {
  VoxelMap map;
  const std::vector<buzz::testing::Box> wall{{{-2, 0.38, 0}, {3.4, 0.42, 3}}};
  for (const double x : {0.0, 2.0, 4.0})
    for (const double y : {0.0, 0.8}) buzz::testing::look_around(map, wall, {x, y, 1});
  EXPECT_GT(way_after_there_and_back(map), 6.5);
}

TEST(FlownWeb, NeverThroughSpaceNobodySaw) {
  EXPECT_GT(way_after_there_and_back(VoxelMap{}), 7.0);
}

TEST(FlownWeb, AShortcutBringsEverythingBeyondItCloser) {
  VoxelMap map;
  for (const double x : {0.0, 2.0, 4.0, 6.0}) buzz::testing::look_around(map, {}, {x, 1.0, 1});
  FlownWeb web;
  fly(web, map, {0, 0, 1}, {0, 3, 1});
  fly(web, map, {0, 3, 1}, {5, 3, 1});
  fly(web, map, {5, 3, 1}, {5, 0, 1});
  const double before = web.way_home_m();
  fly(web, map, {5, 0, 1}, {0, 0, 1});  // closes the ring
  EXPECT_LT(web.way_home_m(), 0.1);
  fly(web, map, {0, 0, 1}, {5, 0, 1});
  EXPECT_NEAR(web.way_home_m(), 5.0, 0.2);
  EXPECT_GT(before, 9.0);
}

TEST(FlownWeb, TakesTheOtherWayWhenOneIsClosed) {
  VoxelMap map;
  for (const double x : {0.0, 2.0, 4.0, 6.0}) buzz::testing::look_around(map, {}, {x, 1.0, 1});
  FlownWeb web;
  fly(web, map, {0, 0, 1}, {0, 3, 1});
  fly(web, map, {0, 3, 1}, {5, 3, 1});
  fly(web, map, {5, 3, 1}, {5, 0, 1});
  fly(web, map, {5, 0, 1}, {0, 0, 1});
  fly(web, map, {0, 0, 1}, {4, 0, 1});
  ASSERT_NEAR(web.way_home_m(), 4.0, 0.2);
  ASSERT_TRUE(web.close({2, 0, 1}, 0.4));
  EXPECT_NEAR(web.way_home_m(), 11.0, 1.0);  // 12 m with square corners
  const auto way = web.way_home();
  EXPECT_NEAR(way.front().x, 4.0, 1e-9);
  EXPECT_NEAR(buzz::norm(way.back()), 1.0, 1e-9);
  for (std::size_t i = 1; i < way.size(); ++i) EXPECT_LT(buzz::norm(way[i] - way[i - 1]), 1.01);
  EXPECT_FALSE(web.close({2, 3, 1}, 0.4));
  EXPECT_TRUE(web.way_home().empty());
  web.reopen();
  EXPECT_NEAR(web.way_home_m(), 4.0, 0.2);
}

namespace {

// The operator walks along y while the drone is off along x. Nobody has seen anything, so only the trail counts.
FlownWeb with_trail(const VoxelMap& map, int steps) {
  FlownWeb web;
  fly(web, map, {0, 0, 1}, {4, 0, 1});
  for (int i = 0; i < steps; ++i) EXPECT_TRUE(web.walk_home_to(static_cast<std::uint32_t>(i), {0, 0.5 * i, 1}, map));
  return web;
}

}  // namespace

TEST(FlownWeb, HomeIsWhereTheOperatorHasWalkedTo) {
  const auto web = with_trail(VoxelMap{}, 7);
  EXPECT_NEAR(web.way_home_m(), 7.0, 0.05);
  const auto way = web.way_home();
  ASSERT_GT(way.size(), 8U);
  EXPECT_NEAR(way.front().x, 4.0, 0.01);
  EXPECT_NEAR(way.back().y, 3.0, 0.01);
}

TEST(FlownWeb, TheOperatorCanWalkUpToTheDrone) {
  VoxelMap map;
  FlownWeb web;
  for (const double x : {0.0, 2.0, 4.0}) buzz::testing::look_around(map, {}, {x, 0.0, 1});
  fly(web, map, {0, 0, 1}, {4, 0, 1});
  for (std::uint32_t i = 0; i < 7; ++i) web.walk_home_to(i, {0.5 * i, 0.3, 1}, map);
  EXPECT_LT(web.way_home_m(), 1.3);
}

TEST(FlownWeb, TakesTheTrailInOrderOnly) {
  VoxelMap map;
  FlownWeb web;
  EXPECT_FALSE(web.walk_home_to(0, {0, 0, 1}, map));  // before takeoff there is nothing to join it to
  web.add({0, 0, 1}, map);
  EXPECT_FALSE(web.walk_home_to(1, {0, 0.5, 1}, map));
  EXPECT_TRUE(web.walk_home_to(0, {0, 0, 1}, map));
  EXPECT_FALSE(web.walk_home_to(0, {0, 0, 1}, map));
  EXPECT_EQ(web.next_step(), 1U);
}

TEST(FlownWeb, FliesOnAfterTheOperatorHasMoved) {
  VoxelMap map;
  auto web = with_trail(map, 7);
  fly(web, map, {4, 0, 1}, {6, 0, 1});
  EXPECT_NEAR(web.way_home_m(), 9.0, 0.1);
  EXPECT_FALSE(web.close({0, 1.2, 1}, 0.2));  // the only way to the operator
  web.reopen();
  EXPECT_NEAR(web.way_home_m(), 9.0, 0.1);
}
