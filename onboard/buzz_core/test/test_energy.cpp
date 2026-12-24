#include "buzz/energy.hpp"

#include <gtest/gtest.h>

#include <cmath>

using buzz::EnergyConfig;
using buzz::EnergyModel;

TEST(Energy, TurnsBackEarlierTheFurtherAwayItIs) {
  EnergyModel e;
  e.take_off(0.0);
  e.measure(0.0, 25.0, 0.45);
  EXPECT_FALSE(e.must_go_home(0.0, 2.0));
  EXPECT_TRUE(e.must_go_home(0.0, 30.0));
}

TEST(Energy, IsHomeAboveTheFloorAtTheSlowestPaceMeasured) {
  const EnergyConfig c;
  for (const double metres : {0.0, 5.0, 20.0, 60.0}) {
    EnergyModel e;
    e.take_off(0.0);
    double t = 0.0, charge = 1.0;
    constexpr double kWatts = 27.0;
    while (!e.must_go_home(t, metres)) {
      t += 0.1;
      charge -= 0.1 * kWatts / c.capacity_j;
      e.measure(t, kWatts, charge + 0.02);  // the gauge shows 2% too much
    }
    const double at_home = charge - kWatts * (7.0 + c.pace_s_per_m * metres) / c.capacity_j;
    EXPECT_GT(at_home, c.floor_share) << metres << " m";
  }
}

TEST(Energy, CountsOnWhenTheGaugeIsSilent) {
  EnergyModel never, silent;
  never.take_off(10.0);
  silent.take_off(10.0);
  silent.measure(10.0, 27.0, 1.0);
  EXPECT_NEAR(never.charge(110.0), silent.charge(110.0), 0.05);
  EXPECT_LT(never.charge(110.0), 0.85);
  EXPECT_TRUE(never.must_go_home(500.0, 0.0));
}

TEST(Energy, DoesNotBelieveThatFlyingIsCheap) {
  EnergyModel e;
  e.take_off(0.0);
  for (double t = 0.0; t < 60.0; t += 0.1) e.measure(t, 3.0, 0.9);
  EXPECT_GT(e.power_w(), 20.0);
  for (double t = 60.0; t < 120.0; t += 0.1) e.measure(t, 40.0, 0.9);
  EXPECT_GT(e.power_w(), 38.0);  // but it does believe that it is expensive
}

TEST(Energy, NonsenseFromTheGaugeIsIgnored) {
  EnergyModel e;
  e.take_off(0.0);
  e.measure(0.0, 25.0, 0.8);
  e.measure(1.0, NAN, 0.9);
  e.measure(1.0, 25.0, INFINITY);
  EXPECT_LE(e.charge(1.0), 0.8);
}
