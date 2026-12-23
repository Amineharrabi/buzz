#include <gtest/gtest.h>

#include <cmath>

#include "buzz/flow_witness.hpp"

using namespace buzz;

namespace {

// Readings of a drone that flies with a steady body speed and turn rate, 1.2 m above the floor.
FlowWitness fly(double seconds, double forward, double left, double yaw_rate, double pitch_rate = 0.0, double blind_at = -1.0) {
  constexpr double kDt = 0.02, kHeight = 1.2;
  FlowWitness w;
  for (int i = 0; i * kDt < seconds; ++i) {
    FlowReading r;
    r.time_s = i * kDt;
    r.period_s = kDt;
    r.quality = std::abs(r.time_s - blind_at) < 0.01 ? 0 : 200;
    r.turn_y = -pitch_rate * kDt;
    r.turn_z = -yaw_rate * kDt;
    r.flow_x = left / kHeight * kDt;
    r.flow_y = forward / kHeight * kDt + r.turn_y;
    w.on_range(r.time_s, kHeight);
    w.on_flow(r);
  }
  return w;
}

}  // namespace

TEST(FlowWitness, MeasuresStraightFlightEvenWhileTilting) {
  const auto moved = fly(3.0, 0.5, -0.2, 0.0, 0.7).moved(1.0, 2.0);
  ASSERT_TRUE(moved);
  EXPECT_NEAR(moved->x, 0.5, 0.02);
  EXPECT_NEAR(moved->y, -0.2, 0.02);
}

TEST(FlowWitness, AnswersInTheDirectionOfTheNoseAtTheEnd) {
  // A quarter turn to the left in one second, always flying forward: the arc ends ahead and to the right of where it began.
  const double rate = 1.5708, speed = 0.5, radius = speed / rate;
  const auto moved = fly(3.0, speed, 0.0, rate).moved(1.0, 2.0);
  ASSERT_TRUE(moved);
  EXPECT_NEAR(moved->x, radius, 0.02);
  EXPECT_NEAR(moved->y, -radius, 0.02);
}

TEST(FlowWitness, SaysNothingAfterABlindMoment) {
  const FlowWitness w = fly(3.0, 0.5, 0.0, 0.0, 0.0, 1.5);
  EXPECT_FALSE(w.moved(1.0, 2.0));
  EXPECT_TRUE(w.moved(1.8, 2.8));
  EXPECT_FALSE(w.moved(2.5, 3.5));
}
