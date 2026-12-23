#include <gtest/gtest.h>

#include "buzz/frames.hpp"

using namespace buzz;

TEST(Frames, EnuNedSwapsAxesAndFlipsUp) {
  const Vec3 ned = swap_enu_ned({1.0, 2.0, 3.0});
  EXPECT_DOUBLE_EQ(ned.x, 2.0);
  EXPECT_DOUBLE_EQ(ned.y, 1.0);
  EXPECT_DOUBLE_EQ(ned.z, -3.0);
}

TEST(Frames, SwapIsItsOwnInverse) {
  const Vec3 v{-4.0, 0.5, 7.0};
  EXPECT_NEAR(norm(swap_enu_ned(swap_enu_ned(v)) - v), 0.0, 1e-12);
}

TEST(Frames, YawEastInEnuIsPlusNinetyInNed) {
  EXPECT_NEAR(swap_yaw_enu_ned(0.0), M_PI / 2, 1e-12);
  EXPECT_NEAR(swap_yaw_enu_ned(M_PI / 2), 0.0, 1e-12);
}

TEST(Frames, YawSwapIsItsOwnInverseAcrossTheWrap) {
  for (double yaw = -3.1; yaw < 3.1; yaw += 0.1) {
    EXPECT_NEAR(wrap_angle(swap_yaw_enu_ned(swap_yaw_enu_ned(yaw)) - yaw), 0.0, 1e-9);
  }
}

TEST(Frames, WrapAngleStaysInRange) {
  for (double a = -20.0; a < 20.0; a += 0.37) {
    const double w = wrap_angle(a);
    EXPECT_GT(w, -M_PI - 1e-12);
    EXPECT_LE(w, M_PI + 1e-12);
    EXPECT_NEAR(std::sin(w), std::sin(a), 1e-9);
  }
}
