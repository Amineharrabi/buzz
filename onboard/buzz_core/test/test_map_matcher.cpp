#include <gtest/gtest.h>

#include <chrono>
#include <cmath>

#include "buzz/map_matcher.hpp"
#include "world_fixture.hpp"

using buzz::FrameFix;
using buzz::MapMatcher;
using buzz::Trust;
using buzz::Vec3;
using buzz::VoxelMap;
using buzz::testing::Box;

namespace {

VoxelMap seen(const std::vector<Box>& boxes, const std::vector<Vec3>& places) {
  VoxelMap map;
  for (int i = 0; i < 3; ++i) {
    for (const Vec3& at : places) buzz::testing::look_around(map, boxes, at);
  }
  return map;
}

// What the depth camera sees, placed where the drone believes it is.
std::vector<VoxelMap::Ray> look(const std::vector<Box>& boxes, const Vec3& eye, double yaw, const FrameFix& truth) {
  std::vector<VoxelMap::Ray> rays;
  for (double up = -0.7; up <= 0.7; up += 0.05) {
    for (double side = -1.3; side <= 1.3; side += 0.05) {
      const double length = std::sqrt(1 + side * side + up * up);
      const Vec3 dir{(std::cos(yaw) - side * std::sin(yaw)) / length, (std::sin(yaw) + side * std::cos(yaw)) / length, up / length};
      double d = INFINITY;
      for (const Box& box : boxes) d = std::min(d, buzz::testing::hit_distance(box, eye, dir));
      const double end = std::min(d, 5.0);
      rays.push_back({truth.from_map(eye + Vec3{dir.x * end, dir.y * end, dir.z * end}), d <= 5.0});
    }
  }
  return rays;
}

double error_at(const FrameFix& fix, const FrameFix& truth, const Vec3& place) { return buzz::norm(fix.to_map(truth.from_map(place)) - place); }

}  // namespace

TEST(MapMatcher, FollowsADriftOfMetresThroughARoomItKnows) {
  const auto boxes = buzz::testing::two_rooms();
  const VoxelMap map = seen(boxes, {{-2.0, 1.5, 1.2}, {2.0, 1.0, 1.2}, {-1.0, -1.5, 1.2}});
  MapMatcher matcher;
  FrameFix truth;
  double worst = 0.0;
  for (int i = 0; i <= 200; ++i) {
    const double t = i / 200.0;
    const Vec3 eye{3.0 - 6.0 * t, 1.5 - 0.3 * std::sin(6.0 * t), 1.2};  // through the door into the other room
    truth.shift = {1.5 * t, -0.9 * t, 0.2 * t};
    truth.yaw = -0.15 * t;
    matcher.match(map, truth.from_map(eye), look(boxes, eye, 3.14 + 0.5 * std::sin(9.0 * t), truth), Trust::kLost);
    worst = std::max(worst, error_at(matcher.fix(), truth, eye));
  }
  EXPECT_LT(worst, 0.2);
  EXPECT_LT(error_at(matcher.fix(), truth, {-3.0, 1.5, 1.2}), 0.05);
  EXPECT_NEAR(matcher.fix().yaw, truth.yaw, 0.02);
}

// Flies along a room it knows, and the position jumps halfway. Returns how far off the fix is in the end.
double error_after_a_jump(bool vision_was_lost, double slid_m = 0.0) {
  const auto boxes = buzz::testing::two_rooms();
  const VoxelMap map = seen(boxes, {{-2.0, 1.5, 1.2}, {2.0, 1.0, 1.2}, {-1.0, -1.5, 1.2}});
  MapMatcher matcher;
  FrameFix truth;
  Vec3 eye{};
  for (int i = 0; i <= 60; ++i) {
    eye = {-3.0 + 0.02 * i, 1.0, 1.2};
    if (i == 30) truth.shift = {0.22, -0.28, 0.05};  // vision came back in the wrong place, and says it is fine
    if (i == 30 && slid_m > 0.0) matcher.slid(slid_m);
    const bool lost = vision_was_lost && i > 20 && i < 30;
    matcher.match(map, truth.from_map(eye), look(boxes, eye, 0.04 * i - 1.2, truth), lost ? Trust::kLost : Trust::kGood);
  }
  return error_at(matcher.fix(), truth, eye);
}

TEST(MapMatcher, FindsItsPlaceAgainAfterAJump) { EXPECT_LT(error_after_a_jump(true), 0.06); }

// Without a loss of vision there are no jumps, so a better fit far away is a coincidence.
TEST(MapMatcher, DoesNotLookForAJumpWhileVisionIsFine) { EXPECT_GT(error_after_a_jump(false), 0.2); }

// Vision slid away and never called itself lost, but the flow sensor noticed.
TEST(MapMatcher, FindsItsPlaceAgainWhenToldAboutASlide) { EXPECT_LT(error_after_a_jump(false, 0.35), 0.06); }

// Nothing measured any movement for some seconds, and the drone slid away meanwhile. Returns how far off it is after so many pictures more.
double error_after_sliding(const Vec3& slide, int pictures, const buzz::MatcherConfig& config = {}) {
  const auto boxes = buzz::testing::two_rooms();
  const VoxelMap map = seen(boxes, {{-2.0, 1.5, 1.2}, {2.0, 1.0, 1.2}, {-1.0, -1.5, 1.2}});
  MapMatcher matcher(config);
  Vec3 eye{-3.0, 1.0, 1.2};
  matcher.match(map, eye, look(boxes, eye, -1.2, {}), Trust::kGood);
  for (int k = 0; k < 20; ++k) matcher.moved_blindly(0.15);
  const FrameFix truth{0.0, slide};
  for (int i = 0; i < pictures; ++i) {
    eye.x += 0.02;
    matcher.match(map, truth.from_map(eye), look(boxes, eye, 0.04 * i - 1.2, truth), Trust::kLost);
  }
  return error_at(matcher.fix(), truth, eye);
}

TEST(MapMatcher, FindsItsPlaceAgainAfterSlidingFarInTheDark) {
  buzz::MatcherConfig near_only;
  near_only.search_m = 0.0;
  for (const Vec3 slide : {Vec3{0.1, 0.62, 0.05}, Vec3{-0.45, -0.4, -0.05}, Vec3{0.3, 0.9, 0.0}, Vec3{-0.8, -0.5, 0.0}}) {
    EXPECT_LT(error_after_sliding(slide, 5), 0.1);  // one voxel
  }
  EXPECT_GT(error_after_sliding({0.3, 0.9, 0.0}, 5, near_only), 0.3);
}

TEST(MapMatcher, LeavesAGoodPositionAlone) {
  const auto boxes = buzz::testing::two_rooms();
  const VoxelMap map = seen(boxes, {{-2.0, 1.5, 1.2}, {2.0, 1.0, 1.2}});
  MapMatcher matcher;
  for (int i = 0; i <= 100; ++i) {
    const Vec3 eye{2.5 - 0.05 * i, 1.5, 1.2};
    matcher.match(map, eye, look(boxes, eye, 3.14, {}), Trust::kGood);
    EXPECT_LT(error_at(matcher.fix(), {}, eye), 0.05);  // half a voxel
  }
}

// Vision is right, but somebody has pushed a cupboard aside since the drone saw it. Returns how far the map pulls the drone along with it
// within so many pictures.
double pulled_away_by_something_moved(int pictures, const buzz::MatcherConfig& config) {
  auto boxes = buzz::testing::two_rooms();
  boxes.push_back({{-2.6, -2.9, 0.0}, {-1.2, -0.6, 2.4}});
  const VoxelMap map = seen(boxes, {{-2.0, 1.5, 1.2}, {-0.6, 0.6, 1.2}});
  boxes.back().low.y += 0.2;
  boxes.back().high.y += 0.2;
  MapMatcher matcher(config);
  Vec3 eye{-2.8, 1.4, 1.2};
  for (int i = 0; i < pictures; ++i) {
    eye.x += 0.05;
    matcher.match(map, eye, look(boxes, eye, -1.57, {}), Trust::kShaky);
  }
  return error_at(matcher.fix(), {}, eye);
}

// Flying past it, for a metre. If the drone goes on looking it does come along in the end, because it cannot tell which of the two is right.
TEST(MapMatcher, IsNotPulledAwayFromAWorkingVisionInPassing) {
  buzz::MatcherConfig all_drift;
  all_drift.vision_drift = 1.0;
  EXPECT_LT(pulled_away_by_something_moved(20, {}), 0.05);
  EXPECT_GT(pulled_away_by_something_moved(20, all_drift), 0.15);
}

TEST(MapMatcher, SaysNothingAboutTheDirectionAlongABareCorridor) {
  const std::vector<Box> corridor{{{-20, -1, -0.2}, {20, 1, 0}}, {{-20, -1, 2.6}, {20, 1, 2.8}}, {{-20, -1.2, 0}, {20, -1, 2.6}}, {{-20, 1, 0}, {20, 1.2, 2.6}}};
  const VoxelMap map = seen(corridor, {{-6, 0, 1.2}, {-3, 0, 1.2}, {0, 0, 1.2}, {3, 0, 1.2}, {6, 0, 1.2}});
  MapMatcher matcher;
  FrameFix truth;
  Vec3 eye{};
  for (int i = 0; i <= 100; ++i) {
    eye = {-4.0 + 0.08 * i, 0, 1.2};
    truth.shift = {0, 0.004 * i, 0};  // only sideways, and that must not spill over into the direction along the corridor
    matcher.match(map, truth.from_map(eye), look(corridor, eye, 0.0, truth), Trust::kLost);
  }
  EXPECT_NEAR(matcher.fix().to_map(truth.from_map(eye)).y, 0.0, 0.08);
  EXPECT_NEAR(matcher.fix().to_map(truth.from_map(eye)).x, eye.x, 0.1);
}

TEST(MapMatcher, KeepsItsFixWhereNothingIsKnown) {
  const auto boxes = buzz::testing::two_rooms();
  const VoxelMap empty;
  MapMatcher matcher;
  matcher.match(empty, {1, 1, 1}, look(boxes, {1, 1, 1}, 0.0, {}), Trust::kLost);
  EXPECT_FALSE(matcher.matched());
  EXPECT_EQ(buzz::norm(matcher.fix().shift), 0.0);
  matcher.match(empty, {1, 1, 1}, {}, Trust::kLost);
  EXPECT_FALSE(matcher.matched());
}

TEST(MapMatcher, IsCheap) {
  const auto boxes = buzz::testing::two_rooms();
  const VoxelMap map = seen(boxes, {{-2.0, 1.5, 1.2}, {2.0, 1.0, 1.2}});
  const auto rays = look(boxes, {1, 1, 1.2}, 3.0, {});
  MapMatcher matcher;
  const auto started = std::chrono::steady_clock::now();
  for (int i = 0; i < 100; ++i) matcher.match(map, {1, 1, 1.2}, rays, Trust::kLost);
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count() / 100;
  RecordProperty("ms", std::to_string(ms));
  std::printf("one match: %.2f ms\n", ms);
  EXPECT_LT(ms, 10.0);
}

TEST(MapMatcher, SearchingAroundIsCheapEnoughToo) {
  const auto boxes = buzz::testing::two_rooms();
  const VoxelMap map = seen(boxes, {{-2.0, 1.5, 1.2}, {2.0, 1.0, 1.2}});
  const auto rays = look({{{-3, -3, 0}, {3, -1.2, 2}}, {{1.9, -3, 0}, {2, 3, 3}}}, {1, 1, 1.2}, 5.0, {});  // another room, so it goes on searching
  MapMatcher matcher;
  matcher.moved_blindly(3.0);
  const auto started = std::chrono::steady_clock::now();
  for (int i = 0; i < 100; ++i) matcher.match(map, {1, 1, 1.2}, rays, Trust::kLost);
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count() / 100;
  std::printf("one search: %.2f ms\n", ms);
  EXPECT_LT(ms, 15.0);
}

TEST(FrameFix, GoesThereAndBack) {
  const FrameFix fix{0.7, {1, -2, 0.5}};
  const Vec3 p{3, 4, 5}, back = fix.from_map(fix.to_map(p));
  EXPECT_NEAR(buzz::norm(back - p), 0.0, 1e-12);
}

// While it docks the drone looks at the operator for half a minute and does not correct its position by the map. It has drifted all the same.
TEST(MapMatcher, KnowsAfterwardsHowFarItMayHaveDriftedWhileItDidNotLook) {
  const auto boxes = buzz::testing::two_rooms();
  const VoxelMap map = seen(boxes, {{-2.0, 1.5, 1.2}, {2.0, 1.0, 1.2}, {-1.0, -1.5, 1.2}});
  const Vec3 eye{-2.0, 1.0, 1.2};
  FrameFix truth;
  truth.shift = {0.10, -0.08, 0.0};
  double off[2]{};
  for (const bool counts : {false, true}) {
    MapMatcher matcher;
    matcher.match(map, eye, look(boxes, eye, 0.4, {}), Trust::kGood);
    for (int i = 0; i < 450; ++i) {
      const Vec3 at = eye + Vec3{0.05 * std::sin(0.7 * i), 0.0, 0.0};
      if (counts) matcher.skip(at, Trust::kGood);
    }
    matcher.match(map, truth.from_map(eye), look(boxes, eye, 0.4, truth), Trust::kGood);
    off[counts] = error_at(matcher.fix(), truth, eye);
  }
  EXPECT_LT(off[1], 0.05);
  EXPECT_LT(off[1], 0.7 * off[0]) << off[0];
}
