#include <gtest/gtest.h>

#include <cmath>

#include "buzz/pose.hpp"

using namespace buzz;

namespace {

constexpr double kPi = 3.14159265358979323846;

void expect_near(const Vec3& a, const Vec3& b, double tolerance = 1e-9) {
  EXPECT_NEAR(a.x, b.x, tolerance);
  EXPECT_NEAR(a.y, b.y, tolerance);
  EXPECT_NEAR(a.z, b.z, tolerance);
}

}  // namespace

TEST(Pose, YawTurnsCounterClockwise) {
  expect_near(rotate(from_yaw(kPi / 2), {1, 0, 0}), {0, 1, 0});
  EXPECT_NEAR(yaw_of(from_yaw(-2.0)), -2.0, 1e-12);
}

TEST(Pose, ConventionsDescribeTheSameAttitude) {
  // Any attitude: turning a body direction and then switching world conventions
  // must equal switching body conventions and then turning.
  const double n = std::sqrt(0.7 * 0.7 + 0.1 * 0.1 + 0.3 * 0.3 + 0.5 * 0.5);
  const Quaternion enu{0.7 / n, 0.1 / n, -0.3 / n, 0.5 / n};
  const Quaternion ned = swap_enu_ned(enu);
  for (const Vec3 v : {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, Vec3{0.2, -0.7, 0.4}}) {
    expect_near(swap_enu_ned(rotate(enu, v)), rotate(ned, {v.x, -v.y, -v.z}));
  }
  EXPECT_NEAR(yaw_of(swap_enu_ned(from_yaw(0.4))), swap_yaw_enu_ned(0.4), 1e-12);
  const Quaternion back = swap_enu_ned(ned);
  EXPECT_NEAR(std::abs(back.w * enu.w + back.x * enu.x + back.y * enu.y + back.z * enu.z), 1.0, 1e-12);
}

TEST(PoseHistory, InterpolatesAndRefusesToGuess) {
  PoseHistory history(1.0);
  EXPECT_FALSE(history.at(0.0));
  for (int i = 0; i <= 20; ++i) history.add(i * 0.1, {{i * 0.1, 0, 0}, from_yaw(i * 0.1)});
  ASSERT_TRUE(history.at(1.55));
  EXPECT_NEAR(history.at(1.55)->position.x, 1.55, 1e-9);
  EXPECT_NEAR(yaw_of(history.at(1.55)->attitude), 1.55, 1e-3);
  EXPECT_TRUE(history.at(2.04));
  EXPECT_FALSE(history.at(2.2));
  EXPECT_FALSE(history.at(0.5));  // forgotten
}
