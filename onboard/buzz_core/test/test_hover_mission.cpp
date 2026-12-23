#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

#include "buzz/hover_mission.hpp"

using namespace buzz;

namespace {

// A drone that obeys perfectly, so the tests exercise only the mission logic.
struct IdealDrone {
  VehicleState state{};
  void step(const HoverCommand& cmd, double dt) {
    state.time_s += dt;
    if (cmd.request_offboard) state.offboard = true;
    if (cmd.request_arm) state.armed = true;
    if (cmd.stream_setpoint && state.armed) {
      state.position = cmd.target;
      state.landed = false;
    }
    if (cmd.request_land) {
      state.position.z = 0.0;
      state.landed = true;
      state.armed = false;
      state.offboard = false;
    }
  }
};

HoverCommand run_until(HoverMission& mission, IdealDrone& drone, HoverPhase stop, double limit_s) {
  HoverCommand cmd;
  const double end = drone.state.time_s + limit_s;
  while (drone.state.time_s < end) {
    cmd = mission.update(drone.state);
    if (cmd.phase == stop) break;
    drone.step(cmd, 0.02);
  }
  return cmd;
}

HoverConfig short_config() {
  HoverConfig c;
  c.hold_s = 5.0;
  return c;
}

}  // namespace

TEST(HoverMission, CompletesNominalFlight) {
  HoverMission mission(short_config());
  IdealDrone drone;
  drone.state.estimate_valid = true;
  const auto cmd = run_until(mission, drone, HoverPhase::kDone, 60.0);
  EXPECT_EQ(cmd.phase, HoverPhase::kDone);
  EXPECT_TRUE(cmd.reason.empty());
}

TEST(HoverMission, NeverArmsWithoutAnEstimate) {
  HoverMission mission(short_config());
  IdealDrone drone;
  for (int i = 0; i < 2000; ++i) {
    const auto cmd = mission.update(drone.state);
    EXPECT_FALSE(cmd.request_arm);
    EXPECT_EQ(cmd.phase, HoverPhase::kWaitEstimate);
    drone.step(cmd, 0.02);
  }
}

TEST(HoverMission, RejectsNonFinitePositionEvenIfMarkedValid) {
  HoverMission mission(short_config());
  IdealDrone drone;
  drone.state.estimate_valid = true;
  drone.state.position.x = std::numeric_limits<double>::quiet_NaN();
  const auto cmd = run_until(mission, drone, HoverPhase::kArming, 10.0);
  EXPECT_EQ(cmd.phase, HoverPhase::kWaitEstimate);
}

TEST(HoverMission, StreamsSetpointsBeforeAskingForOffboard) {
  HoverMission mission(short_config());
  IdealDrone drone;
  drone.state.estimate_valid = true;
  double first_stream = -1.0;
  double first_request = -1.0;
  while (first_request < 0.0 && drone.state.time_s < 20.0) {
    const auto cmd = mission.update(drone.state);
    if (cmd.stream_setpoint && first_stream < 0.0) first_stream = drone.state.time_s;
    if (cmd.request_offboard) first_request = drone.state.time_s;
    drone.step(cmd, 0.02);
  }
  ASSERT_GE(first_stream, 0.0);
  EXPECT_GE(first_request - first_stream, 0.99);
}

TEST(HoverMission, LandsWhenEstimateIsLostInFlight) {
  HoverMission mission(short_config());
  IdealDrone drone;
  drone.state.estimate_valid = true;
  run_until(mission, drone, HoverPhase::kHolding, 30.0);
  drone.state.estimate_valid = false;
  const auto cmd = mission.update(drone.state);
  EXPECT_EQ(cmd.phase, HoverPhase::kLanding);
  EXPECT_TRUE(cmd.request_land);
  EXPECT_FALSE(cmd.stream_setpoint);
  EXPECT_EQ(cmd.reason, "position estimate lost");
}

TEST(HoverMission, LandsWhenBlownFarFromTheHoldPoint) {
  HoverMission mission(short_config());
  IdealDrone drone;
  drone.state.estimate_valid = true;
  run_until(mission, drone, HoverPhase::kHolding, 30.0);
  drone.state.position.x += 1.5;
  EXPECT_EQ(mission.update(drone.state).phase, HoverPhase::kLanding);
}

TEST(HoverMission, GivesUpOnTheGroundIfArmingIsRefused) {
  HoverMission mission(short_config());
  IdealDrone drone;
  drone.state.estimate_valid = true;
  HoverCommand cmd;
  while (drone.state.time_s < 60.0) {
    cmd = mission.update(drone.state);
    drone.state.time_s += 0.02;  // the drone ignores every request
  }
  EXPECT_EQ(cmd.phase, HoverPhase::kAborted);
  EXPECT_EQ(cmd.reason, "arming refused");
  EXPECT_FALSE(cmd.stream_setpoint);
}

TEST(HoverMission, ClimbTargetNeverJumps) {
  HoverMission mission(short_config());
  IdealDrone drone;
  drone.state.estimate_valid = true;
  double last = 0.0;
  while (mission.phase() != HoverPhase::kHolding && drone.state.time_s < 30.0) {
    const auto cmd = mission.update(drone.state);
    EXPECT_LE(std::abs(cmd.target.z - last), 0.4 * 0.1 + 1e-9);
    last = cmd.target.z;
    drone.step(cmd, 0.02);
  }
  EXPECT_EQ(mission.phase(), HoverPhase::kHolding);
}

TEST(HoverMission, RejectsBadConfig) {
  HoverConfig bad;
  bad.height_m = 0.0;
  EXPECT_THROW(HoverMission{bad}, std::invalid_argument);
}
