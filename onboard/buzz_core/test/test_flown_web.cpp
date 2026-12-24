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
