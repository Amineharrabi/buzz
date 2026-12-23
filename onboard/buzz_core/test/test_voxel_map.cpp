#include <gtest/gtest.h>

#include "world_fixture.hpp"

using buzz::Cell;
using buzz::Vec3;
using buzz::VoxelMap;

TEST(VoxelMap, StartsUnknownAndUnblocked) {
  const VoxelMap map;
  const Cell c = map.cell({0.0, 0.0, 1.0});
  EXPECT_FALSE(map.known(c));
  EXPECT_FALSE(map.occupied(c));
  EXPECT_FALSE(map.blocked(c));
}

TEST(VoxelMap, CellAndCentreAgree) {
  const VoxelMap map;
  for (const Vec3 p : {Vec3{0.01, -3.27, 1.4}, Vec3{-12.9, 7.77, 9.2}}) {
    const Vec3 c = map.centre(map.cell(p));
    EXPECT_LE(std::abs(c.x - p.x), 0.0501);
    EXPECT_LE(std::abs(c.y - p.y), 0.0501);
    EXPECT_LE(std::abs(c.z - p.z), 0.0501);
  }
}

TEST(VoxelMap, TwoSightingsMakeAnObstacleAndOneDoesNot) {
  VoxelMap map;
  const Vec3 wall{2.05, 0.05, 1.05};
  map.insert({0.05, 0.05, 1.05}, {{wall, true}});
  EXPECT_FALSE(map.occupied(map.cell(wall)));
  map.insert({0.05, 0.05, 1.05}, {{wall, true}});
  EXPECT_TRUE(map.occupied(map.cell(wall)));
  EXPECT_TRUE(map.known(map.cell({1.05, 0.05, 1.05})));
  EXPECT_FALSE(map.occupied(map.cell({1.05, 0.05, 1.05})));
}

TEST(VoxelMap, SeeingThroughClearsAnObstacleAndItsMargin) {
  VoxelMap map;
  const Vec3 eye{0.05, 0.05, 1.05}, spot{2.05, 0.05, 1.05};
  for (int i = 0; i < 3; ++i) map.insert(eye, {{spot, true}});
  ASSERT_TRUE(map.blocked(map.cell({1.95, 0.05, 1.05})));
  for (int i = 0; i < 40; ++i) map.insert(eye, {{{4.05, 0.05, 1.05}, false}});
  EXPECT_FALSE(map.occupied(map.cell(spot)));
  EXPECT_FALSE(map.blocked(map.cell({1.95, 0.05, 1.05})));
  EXPECT_EQ(map.crowding(map.cell({1.95, 0.05, 1.05})), 0.0);
}

TEST(VoxelMap, EmptyRaysClearLeftoversButProveNothing) {
  VoxelMap map;
  const Vec3 eye{0, 0, 1}, echo{1.0, 0.0, 1.0}, beyond{1.5, 0.0, 1.0};
  for (int i = 0; i < 2; ++i) map.insert(eye, {{echo, true}});
  ASSERT_TRUE(map.occupied(map.cell(echo)));
  for (int i = 0; i < 6; ++i) map.insert(eye, {{beyond, false, true}});
  EXPECT_FALSE(map.occupied(map.cell(echo)));
  EXPECT_FALSE(map.known(map.cell({1.3, 0.0, 1.0})));
}

TEST(VoxelMap, DustDoesNotBecomeAWall) {
  // 5 of 100 rays end 0.45 m ahead, the others on a wall 3 m away.
  const Vec3 eye{0, 0, 1}, near{0.45, 0.0, 1.0}, far{3.05, 0.0, 1.0};
  std::vector<VoxelMap::Ray> rays(95, {far, true});
  rays.insert(rays.end(), 5, {near, true});
  VoxelMap map, clear_air;
  for (int i = 0; i < 10; ++i) {
    map.insert(eye, rays, true);
    clear_air.insert(eye, rays);
  }
  EXPECT_FALSE(map.occupied(map.cell(near)));
  EXPECT_TRUE(map.occupied(map.cell(far)));
  EXPECT_TRUE(clear_air.occupied(clear_air.cell(near)));  // without dust the same echoes mean a wire
  std::vector<VoxelMap::Ray> solid(50, {near, true});
  for (int i = 0; i < 10; ++i) map.insert(eye, solid, true);
  EXPECT_TRUE(map.occupied(map.cell(near)));
}

TEST(VoxelMap, AThinWireSurvivesTheRaysThatPassIt) {
  VoxelMap map;
  const Vec3 eye{0.05, 0.05, 1.05};
  const Vec3 wire{2.05, 0.05, 1.05};
  for (int i = 0; i < 10; ++i) {
    std::vector<VoxelMap::Ray> rays{{wire, true}};
    // Same voxel, but these rays slip past the wire and hit the wall behind.
    for (double y : {0.02, 0.04, 0.08}) rays.push_back({{4.0, y * 2.0, 1.05}, true});
    map.insert(eye, rays);
  }
  EXPECT_TRUE(map.occupied(map.cell(wire)));
}

TEST(VoxelMap, OutsideCountsAsBlocked) {
  const VoxelMap map;
  EXPECT_TRUE(map.blocked(map.cell({100.0, 0.0, 1.0})));
  EXPECT_FALSE(map.clear_line({0.0, 0.0, 1.0}, {100.0, 0.0, 1.0}));
}

TEST(VoxelMap, KeepsTheWholeDroneAwayFromWalls) {
  VoxelMap map;
  const auto rooms = buzz::testing::two_rooms();
  for (int i = 0; i < 3; ++i) buzz::testing::look_around(map, rooms, {-2.0, 1.5, 1.2});
  // The drone is 5 cm to each side. Its centre must stay further than that from the wall at x = -0.1.
  EXPECT_TRUE(map.blocked(map.cell({-0.2, 0.0, 1.2})));
  EXPECT_FALSE(map.blocked(map.cell({-0.6, 0.0, 1.2})));
  EXPECT_FALSE(map.blocked(map.cell({0.0, 1.5, 1.2})));  // the middle of the door is open
  EXPECT_TRUE(map.clear_line({-2.0, 1.5, 1.2}, {1.0, 1.5, 1.2}));
  EXPECT_FALSE(map.clear_line({-2.0, 0.0, 1.2}, {1.0, 0.0, 1.2}));
}

TEST(VoxelMap, GlassFillsItsFrameAndStays) {
  VoxelMap map;
  for (int i = 0; i < 3; ++i) buzz::testing::look_around(map, buzz::testing::two_rooms(), {-2.0, 1.5, 1.2});
  ASSERT_TRUE(map.clear_line({-1.0, 1.5, 1.2}, {1.0, 1.5, 1.2}));
  map.add_glass({0.0, 1.5, 1.2}, {1.0, 0.0, 0.0}, 0.9, {});
  EXPECT_FALSE(map.clear_line({-1.0, 1.5, 1.2}, {1.0, 1.5, 1.2}));
  EXPECT_FALSE(map.clear_line({-1.0, 1.3, 0.6}, {1.0, 1.3, 0.6}));
  EXPECT_TRUE(map.clear_line({-1.0, 1.5, 1.2}, {-0.5, 1.5, 1.2}));  // the space in front stays usable
  for (int i = 0; i < 40; ++i) buzz::testing::look_around(map, buzz::testing::two_rooms(), {-1.0, 1.9, 1.2});
  EXPECT_FALSE(map.clear_line({-1.0, 1.5, 1.2}, {1.0, 1.5, 1.2}));
}

TEST(VoxelMap, ThereIsNoGlassWhereTheDroneHasFlown) {
  VoxelMap map;
  const std::vector<buzz::Vec3> flown{{-1.0, 1.5, 1.2}, {-0.2, 1.5, 1.2}, {0.2, 1.5, 1.2}, {1.0, 1.5, 1.2}};
  map.add_glass({0.0, 0.7, 1.2}, {1.0, 0.0, 0.0}, 1.5, flown);
  EXPECT_TRUE(map.clear_line({-1.0, 1.5, 1.2}, {1.0, 1.5, 1.2}));
  EXPECT_FALSE(map.clear_line({-1.0, 0.7, 1.2}, {1.0, 0.7, 1.2}));
}
