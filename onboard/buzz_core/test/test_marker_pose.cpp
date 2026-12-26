#include <gtest/gtest.h>

#include <cmath>

#include "buzz/marker_pose.hpp"

using namespace buzz;

namespace {
constexpr std::array<double, 9> kUpright{1, 0, 0, 0, 1, 0, 0, 0, 1};  // read from straight ahead
}

TEST(MarkerPose, StraightAheadItLooksBackAtTheDrone) {
  const Pose seen = marker_in_body(kUpright, {0.0, 0.0, 0.5}, {}, true);
  EXPECT_NEAR(seen.position.x, 0.55, 1e-9);
  EXPECT_NEAR(seen.position.y, 0.025, 1e-9);
  EXPECT_NEAR(seen.position.z, 0.0, 1e-9);
  const Vec3 front = rotate(seen.attitude, {1, 0, 0}), up = rotate(seen.attitude, {0, 0, 1});
  EXPECT_NEAR(front.x, -1.0, 1e-9);
  EXPECT_NEAR(up.z, 1.0, 1e-9);
}

TEST(MarkerPose, RightInThePictureIsRightOfTheDrone) {
  const Pose seen = marker_in_body(kUpright, {0.1, 0.2, 0.5}, {}, false);
  EXPECT_NEAR(seen.position.y, -0.125, 1e-9);
  EXPECT_NEAR(seen.position.z, -0.2, 1e-9);
}

TEST(MarkerPose, TurnsWithTheMarker) {
  // The marker is turned by 0.3 rad about the vertical. In the camera's frame that axis points down.
  for (const double a : {-0.3, 0.3, 1.2}) {
    const std::array<double, 9> turn{std::cos(a), 0, std::sin(a), 0, 1, 0, -std::sin(a), 0, std::cos(a)};
    const Pose seen = marker_in_body(turn, {0.0, 0.0, 0.5}, {}, true);
    const Vec3 front = rotate(seen.attitude, {1, 0, 0});  // their z axis, the other way round
    EXPECT_NEAR(front.x, -std::cos(a), 1e-9);
    EXPECT_NEAR(front.y, std::sin(a), 1e-9);
    EXPECT_NEAR(rotate(seen.attitude, {0, 0, 1}).z, 1.0, 1e-9);
  }
}
