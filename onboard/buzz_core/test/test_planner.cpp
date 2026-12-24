#include <gtest/gtest.h>

#include <chrono>
#include <random>

#include "buzz/path_follower.hpp"
#include "buzz/planner.hpp"
#include "world_fixture.hpp"

using buzz::Planner;
using buzz::PlanResult;
using buzz::Vec3;
using buzz::VoxelMap;

namespace {

double closest(const std::vector<Vec3>& path, const std::vector<buzz::testing::Box>& boxes) {
  double best = INFINITY;
  for (std::size_t i = 1; i < path.size(); ++i) {
    for (double t = 0.0; t <= 1.0; t += 0.01) {
      const Vec3 p = path[i - 1] + Vec3{t * (path[i].x - path[i - 1].x), t * (path[i].y - path[i - 1].y), t * (path[i].z - path[i - 1].z)};
      for (const auto& b : boxes) {
        const Vec3 d{std::max({b.low.x - p.x, 0.0, p.x - b.high.x}), std::max({b.low.y - p.y, 0.0, p.y - b.high.y}),
                     std::max({b.low.z - p.z, 0.0, p.z - b.high.z})};
        best = std::min(best, buzz::norm(d));
      }
    }
  }
  return best;
}

VoxelMap seen_rooms() {
  VoxelMap map;
  for (int i = 0; i < 3; ++i) {
    buzz::testing::look_around(map, buzz::testing::two_rooms(), {-2.0, 1.5, 1.2});
    buzz::testing::look_around(map, buzz::testing::two_rooms(), {2.0, 1.0, 1.2});
  }
  return map;
}

}  // namespace

TEST(Planner, GoesStraightWhenNothingIsInTheWay) {
  const VoxelMap map;
  Planner planner;
  std::vector<Vec3> path;
  ASSERT_EQ(planner.plan(map, {0, 0, 1}, {3, 1, 1.5}, path), PlanResult::kFound);
  ASSERT_EQ(path.size(), 2U);
  EXPECT_NEAR(path.back().x, 3.0, 1e-9);
  EXPECT_NEAR(path.back().z, 1.5, 1e-9);
}

TEST(Planner, FindsTheDoorAndKeepsItsDistance) {
  const VoxelMap map = seen_rooms();
  Planner planner;
  std::vector<Vec3> path;
  ASSERT_EQ(planner.plan(map, {-2.5, -2.0, 1.2}, {2.5, -2.0, 1.2}, path), PlanResult::kFound);
  EXPECT_GE(closest(path, buzz::testing::two_rooms()), 0.12);
  EXPECT_NEAR(path.back().x, 2.5, 1e-9);
}

TEST(Planner, RatherGoesAroundThanOver) {
  // A wall 1.7 m high that ends 1 m to the side. Over it is the shorter way.
  const std::vector<buzz::testing::Box> wall{{{-0.1, -3.0, 0.0}, {0.1, 1.0, 1.7}}, {{-4, -4, -0.2}, {4, 4, 0}}};
  VoxelMap map;
  for (int i = 0; i < 3; ++i) {
    for (const Vec3 eye : {Vec3{-1.5, 0.5, 1.0}, Vec3{1.5, 0.5, 1.0}, Vec3{0.0, 0.5, 2.4}}) buzz::testing::look_around(map, wall, eye);
  }
  const auto highest = [&](double factor) {
    buzz::PlannerConfig config;
    config.climb_factor = factor;
    Planner planner(config);
    std::vector<Vec3> path;
    EXPECT_EQ(planner.plan(map, {-1.2, 0.0, 1.0}, {1.2, 0.0, 1.0}, path), PlanResult::kFound);
    return std::max_element(path.begin(), path.end(), [](const Vec3& a, const Vec3& b) { return a.z < b.z; })->z;
  };
  EXPECT_GT(highest(1.0), 1.7);
  EXPECT_LT(highest(buzz::PlannerConfig{}.climb_factor), 1.3);
}

TEST(Planner, MovesABlockedGoalToFreeSpaceNearby) {
  const VoxelMap map = seen_rooms();
  Planner planner;
  std::vector<Vec3> path;
  ASSERT_EQ(planner.plan(map, {-2.0, 1.5, 1.2}, {-3.95, 1.5, 1.2}, path), PlanResult::kFound);
  EXPECT_LT(buzz::norm(path.back() - Vec3{-3.95, 1.5, 1.2}), 0.5);
  EXPECT_FALSE(map.blocked(map.cell(path.back())));
}

TEST(Planner, SearchingInPortionsGivesTheSamePath) {
  const VoxelMap map = seen_rooms();
  Planner planner;
  std::vector<Vec3> whole, path;
  ASSERT_EQ(planner.plan(map, {-2.5, -2.0, 1.2}, {2.5, -2.0, 1.2}, whole), PlanResult::kFound);
  planner.begin(map, {-2.5, -2.0, 1.2}, {2.5, -2.0, 1.2});
  int portions = 1;
  std::optional<PlanResult> result;
  for (; !(result = planner.advance(map, 500, path)); ++portions) ASSERT_LT(portions, 1000);
  EXPECT_EQ(*result, PlanResult::kFound);
  EXPECT_GT(portions, 3);
  ASSERT_EQ(path.size(), whole.size());
  for (std::size_t i = 0; i < path.size(); ++i) EXPECT_LT(buzz::norm(path[i] - whole[i]), 1e-9);
}

TEST(Planner, CostsRiseWithClimbingAndUnseenSpace) {
  const VoxelMap map = seen_rooms();
  const Planner planner;
  const double level = planner.cost_of(map, {{-2.5, 0.0, 1.2}, {-1.5, 0.0, 1.2}});
  EXPECT_NEAR(level, 1.0, 0.1);
  EXPECT_NEAR(planner.cost_of(map, {{-2.0, 0.0, 0.8}, {-2.0, 0.0, 1.8}}), buzz::PlannerConfig{}.climb_factor * level, 0.6);
  EXPECT_NEAR(planner.cost_of(VoxelMap{}, {{-2.5, 0.0, 1.2}, {-1.5, 0.0, 1.2}}), buzz::PlannerConfig{}.unknown_cost, 0.1);
  EXPECT_TRUE(std::isinf(planner.cost_of(map, {{-2.0, 0.0, 1.2}, {2.0, 0.0, 1.2}})));  // through the wall
}

TEST(Planner, TakesNoUnseenShortcutIfTheKnownWayIsWorthMore) {
  // The drone has only seen the way it came: 2 m to the side, 2 m ahead and 2 m back.
  VoxelMap map;
  const std::vector<Vec3> way{{0, 0, 1}, {0, 2, 1}, {2, 2, 1}, {2, 0, 1}};
  for (std::size_t i = 1; i < way.size(); ++i) {
    std::vector<VoxelMap::Ray> rays;
    for (double a = -0.2; a <= 0.2; a += 0.05) {
      for (double b = -0.2; b <= 0.2; b += 0.05) rays.push_back({way[i] + Vec3{a, a, b}, false});
    }
    map.insert(way[i - 1], rays);
  }
  Planner planner;
  std::vector<Vec3> path;
  planner.set_unknown_cost(2.5);
  ASSERT_EQ(planner.plan(map, way.front(), way.back(), path), PlanResult::kFound);
  EXPECT_EQ(path.size(), 2U);  // straight there
  planner.set_unknown_cost(10.0);
  ASSERT_EQ(planner.plan(map, way.front(), way.back(), path), PlanResult::kFound);
  const auto furthest = std::max_element(path.begin(), path.end(), [](const Vec3& a, const Vec3& b) { return a.y < b.y; });
  EXPECT_GT(furthest->y, 1.5);
}

TEST(Planner, AFreePathIsNeverRefusedByTheFollower) {
  const VoxelMap map = seen_rooms();
  const Planner planner;
  std::mt19937 dice(7);
  std::uniform_real_distribution<double> x(-3.5, 3.5), y(-2.5, 2.5), z(0.4, 2.2);
  int free = 0;
  for (int i = 0; i < 3000; ++i) {
    const std::vector<Vec3> path{{x(dice), y(dice), z(dice)}, {x(dice), y(dice), z(dice)}, {x(dice), y(dice), z(dice)}};
    if (std::isinf(planner.cost_of(map, path))) continue;
    ++free;
    buzz::PathFollower follower;
    follower.start(path, 0.0);
    EXPECT_FALSE(follower.blocked_within(map, 100.0));
  }
  EXPECT_GT(free, 100);
}

TEST(Planner, SaysSoWhenThereIsNoWay) {
  auto boxes = buzz::testing::two_rooms();
  boxes.push_back({{-0.1, 1.05, 0.0}, {0.1, 1.95, 2.1}});  // brick up the door
  VoxelMap map;
  for (int i = 0; i < 3; ++i) buzz::testing::look_around(map, boxes, {-2.0, 0.0, 1.2}, 8.0);
  for (int i = 0; i < 3; ++i) buzz::testing::look_around(map, boxes, {2.0, 0.0, 1.2}, 8.0);
  Planner planner;
  std::vector<Vec3> path;
  EXPECT_NE(planner.plan(map, {-2.0, 0.0, 1.2}, {2.0, 0.0, 1.2}, path), PlanResult::kFound);
  EXPECT_TRUE(path.empty());
}

TEST(Planner, StaysWithinItsTimeBudget) {
  const VoxelMap map = seen_rooms();
  Planner planner;
  std::vector<Vec3> path;
  planner.plan(map, {-2.5, -2.0, 1.2}, {2.5, -2.0, 1.2}, path);  // first call allocates memory
  const auto t0 = std::chrono::steady_clock::now();
  planner.plan(map, {-2.5, -2.0, 1.2}, {2.5, -2.0, 1.2}, path);
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  RecordProperty("plan_ms", std::to_string(ms));
  EXPECT_LT(ms, 200.0);
}

namespace {

// One long room with a wall across it. The only way past the wall is a gap at the far end, first away from the goal.
std::vector<buzz::testing::Box> long_detour(bool open) {
  std::vector<buzz::testing::Box> boxes{{{-7, -7, -0.2}, {7, 7, 0.0}}, {{-7, -7, 2.6}, {7, 7, 2.8}},
                                        {{-7, -7, 0}, {-6.9, 7, 2.6}}, {{6.9, -7, 0}, {7, 7, 2.6}},
                                        {{-7, -7, 0}, {7, -6.9, 2.6}}, {{-7, 6.9, 0}, {7, 7, 2.6}}};
  boxes.push_back({{-0.1, -7, 0}, {0.1, open ? 5.5 : 7.0, 2.6}});
  return boxes;
}

VoxelMap seen_from_one_side(const std::vector<buzz::testing::Box>& boxes) {
  VoxelMap map;
  for (int i = 0; i < 3; ++i) {
    for (const Vec3 at : {Vec3{-3.0, -4.0, 1.2}, Vec3{-1.5, 0.0, 1.2}, Vec3{-3.0, 4.0, 1.2}, Vec3{-1.0, -5.0, 1.2}}) buzz::testing::look_around(map, boxes, at);
  }
  return map;
}

}  // namespace

TEST(Planner, FindsLongDetoursThroughUnseenSpace) {
  const VoxelMap map = seen_from_one_side(long_detour(true));
  Planner planner;
  planner.set_unknown_cost(10.0);
  std::vector<Vec3> path;
  ASSERT_EQ(planner.plan(map, {-1, -5, 1.2}, {3, -5, 1.2}, path), PlanResult::kFound);
  EXPECT_TRUE(planner.used_overview());
  EXPECT_LT(planner.cells_searched(), 20000);
  EXPECT_GE(closest(path, long_detour(true)), 0.05);
}

TEST(Planner, KnowsWhenAClosetHasNoDoor) {
  // Starting outside, a plain search would have to look everywhere else before it knows.
  const std::vector<buzz::testing::Box> closet{{{-1, -1, -0.2}, {1, 1, 0}}, {{-1, -1, 2.0}, {1, 1, 2.2}}, {{-1.2, -1, 0}, {-1, 1, 2}},
                                               {{1, -1, 0}, {1.2, 1, 2}}, {{-1, -1.2, 0}, {1, -1, 2}}, {{-1, 1, 0}, {1, 1.2, 2}}};
  VoxelMap map;
  for (int i = 0; i < 3; ++i) buzz::testing::look_around(map, closet, {0, 0, 1});
  Planner planner;
  std::vector<Vec3> path;
  EXPECT_EQ(planner.plan(map, {4, 0, 1}, {0, 0, 1}, path), PlanResult::kNoPath);
}

// A block of the overview must not reach past a thin wall, whatever its angle, or the search trusts a way that is not there.
// The floor behind a wall is often out of sight. What lies below it is not a way to the other side.
TEST(Planner, DoesNotTunnelBelowAWall) {
  const std::vector<buzz::testing::Box> street{{{-20, -20, 0}, {0, 20, 9.9}}};  // a wall that begins at x=0, on ground it cannot see
  VoxelMap map;
  map.restart_at({3, 0, 0.05});
  for (int i = 0; i < 3; ++i) buzz::testing::look_around(map, street, {3, 0, 1.0});
  EXPECT_TRUE(map.blocked(map.cell({6, 6, -0.4})));
  EXPECT_FALSE(map.blocked(map.cell({6, 6, 1.0})));
  EXPECT_FALSE(map.blocked(map.cell({3.5, 0, -0.4})));  // seen to be free, as in a stairwell going down
}

TEST(VoxelMap, KnowsNothingAboutPlacesOutside) {
  const VoxelMap map;
  for (const Vec3& far : {Vec3{500, 0, 1}, Vec3{-500, 0, 1}, Vec3{0, 500, 1}, Vec3{0, 0, 500}, Vec3{0, 0, -500}}) {
    EXPECT_FALSE(map.occupied(map.cell(far)));
    EXPECT_FALSE(map.known(map.cell(far)));
    EXPECT_TRUE(map.blocked(map.cell(far)));
  }
}

TEST(Planner, SlantingWallsDoNotLeak) {
  VoxelMap map;
  std::vector<VoxelMap::Ray> rays;
  for (double along = -8.0; along <= 8.0; along += 0.03) {
    for (double z = -0.9; z <= 9.9; z += 0.05) rays.push_back({{0.7 * along, 0.7 * along, z}, true});
  }
  // A closed triangle: the slanting wall and the two edges of a corner.
  for (double x = -5.6; x <= 5.6; x += 0.05) {
    for (double z = -0.9; z <= 9.9; z += 0.05) {
      rays.push_back({{x, -5.6, z}, true});
      rays.push_back({{5.6, x, z}, true});
    }
  }
  for (const auto& ray : rays) {
    for (int i = 0; i < 2; ++i) map.insert(ray.end, {ray});
  }
  map.allow_squeezing(true);
  Planner planner;
  std::vector<Vec3> path;
  EXPECT_EQ(planner.plan(map, {-3, 3, 1}, {3, -3, 1}, path), PlanResult::kNoPath);
}
