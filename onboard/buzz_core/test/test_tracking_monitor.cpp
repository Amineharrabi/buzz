#include <gtest/gtest.h>

#include "buzz/tracking_monitor.hpp"

using buzz::TrackingInput;
using buzz::TrackingMonitor;
using buzz::Trust;

namespace {

constexpr TrackingInput kGood{true, false, 0.0};
constexpr TrackingInput kWeak{false, true, 0.0};
constexpr TrackingInput kNone{false, false, 0.0};

// Feeds 20 estimates per second and returns the time at which trust became `wanted`, or -1.
double time_until(TrackingMonitor& m, double from, double to, const TrackingInput& input, Trust wanted) {
  for (double t = from; t < to; t += 0.05) {
    if (m.on_estimate(t, input) == wanted) return t - from;
  }
  return -1.0;
}

}  // namespace

TEST(TrackingMonitor, TrustsNothingUntilItIsProven) {
  TrackingMonitor m;
  EXPECT_EQ(m.trust(), Trust::kLost);
  EXPECT_NEAR(time_until(m, 0.0, 5.0, kGood, Trust::kGood), 1.0, 0.1);
}

TEST(TrackingMonitor, NoticesEveryKindOfLossWithinOneSecond) {
  for (const TrackingInput& bad : {kWeak, kNone}) {
    TrackingMonitor m;
    time_until(m, 0.0, 5.0, kGood, Trust::kGood);
    double noticed = -1.0;
    for (double t = 5.0; t < 7.0 && noticed < 0.0; t += 0.05) {
      if (m.on_estimate(t, bad) != Trust::kGood) noticed = t - 5.0;
    }
    EXPECT_GE(noticed, 0.0);
    EXPECT_LT(noticed, 1.0);
  }
}

TEST(TrackingMonitor, NoticesSilence) {
  TrackingMonitor m;
  time_until(m, 0.0, 5.0, kGood, Trust::kGood);
  const double last = 1.0;
  EXPECT_EQ(m.on_tick(last + 0.1), Trust::kGood);
  EXPECT_EQ(m.on_tick(last + 0.7), Trust::kLost);
}

TEST(TrackingMonitor, AJumpIsALossAtOnce) {
  TrackingMonitor m;
  time_until(m, 0.0, 5.0, kGood, Trust::kGood);
  EXPECT_EQ(m.on_estimate(1.05, {true, false, 0.6}), Trust::kLost);
}

TEST(TrackingMonitor, OneBadFrameIsForgiven) {
  TrackingMonitor m;
  time_until(m, 0.0, 5.0, kGood, Trust::kGood);
  EXPECT_EQ(m.on_estimate(1.05, kNone), Trust::kGood);
  EXPECT_EQ(m.on_estimate(1.10, kGood), Trust::kGood);
}

TEST(TrackingMonitor, FlickeringDoesNotRestoreTrust) {
  TrackingMonitor m;
  time_until(m, 0.0, 5.0, kGood, Trust::kGood);
  time_until(m, 1.05, 3.0, kNone, Trust::kLost);
  for (double t = 3.0; t < 8.0; t += 0.5) {
    m.on_estimate(t, kGood);
    m.on_estimate(t + 0.05, kNone);
    m.on_estimate(t + 0.10, kNone);
    EXPECT_NE(m.trust(), Trust::kGood);
  }
}

TEST(TrackingMonitor, SteadyWeakMatchingIsUsableButNeverGood) {
  TrackingMonitor m;
  EXPECT_NEAR(time_until(m, 0.0, 5.0, kWeak, Trust::kShaky), 2.6, 0.3);
  EXPECT_LT(time_until(m, 5.0, 9.0, kWeak, Trust::kGood), 0.0);
}
