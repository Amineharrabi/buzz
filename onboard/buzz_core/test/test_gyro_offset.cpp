#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "buzz/gyro_offset.hpp"

using buzz::GyroOffset;

namespace {

// Feeds readings at 250 Hz. `sway` turns the drone back and forth, `turn` turns it steadily.
void feed(GyroOffset& g, double from, double to, double sway, double turn = 0.0) {
  std::mt19937 dice(3);
  std::normal_distribution<double> gyro(0.0, 0.0009), accel(0.0, 0.007);
  for (double t = from; t < to; t += 0.004) {
    const double moving = sway * std::sin(6.0 * t) + turn;
    g.add(t, {accel(dice), accel(dice), 9.81 + accel(dice)}, {0.003 + gyro(dice), -0.002 + gyro(dice), 0.0015 + moving + gyro(dice)});
  }
}

}  // namespace

TEST(GyroOffset, IsMeasuredWithinTwoSecondsOfStandingStill) {
  GyroOffset g;
  feed(g, 0.0, 1.9, 0.0);
  EXPECT_FALSE(g.value());
  feed(g, 1.9, 2.1, 0.0);
  ASSERT_TRUE(g.value());
  EXPECT_NEAR((*g.value())[0], 0.003, 2e-4);
  EXPECT_NEAR((*g.value())[1], -0.002, 2e-4);
  EXPECT_NEAR((*g.value())[2], 0.0015, 2e-4);
}

TEST(GyroOffset, IsNotTakenFromAMovingDrone) {
  GyroOffset carried, turning;
  feed(carried, 0.0, 10.0, 0.2);
  EXPECT_FALSE(carried.value());
  feed(turning, 0.0, 10.0, 0.0, 0.1);
  EXPECT_FALSE(turning.value());
}

TEST(GyroOffset, IsMeasuredOnceTheDroneComesToRest) {
  GyroOffset g;
  feed(g, 0.0, 5.0, 0.2);
  EXPECT_FALSE(g.value());
  feed(g, 5.0, 9.5, 0.0);
  ASSERT_TRUE(g.value());
  EXPECT_NEAR((*g.value())[2], 0.0015, 2e-4);
}

TEST(GyroOffset, StaysAsItWasInFlight) {
  GyroOffset g;
  feed(g, 0.0, 3.0, 0.0);
  ASSERT_TRUE(g.value());
  const auto before = *g.value();
  feed(g, 3.0, 9.0, 0.3);
  EXPECT_EQ(*g.value(), before);
}
