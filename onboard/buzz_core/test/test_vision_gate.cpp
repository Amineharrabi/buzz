#include <gtest/gtest.h>

#include "buzz/vision_gate.hpp"

using namespace buzz;

namespace {

struct Bench {
  VisionGate gate;
  PoseHistory autopilot{60.0};
  FlowWitness flow;
  double flow_speed{0.0};    // forward, as the flow sensor sees it
  double vision_speed{0.0};  // forward, as vision sees it
  double t{0.0};

  // Vision at 20 Hz for some seconds, standing at the given place in its own frame.
  std::optional<VisionOutput> run(double seconds, const Pose& vision, bool good) {
    std::optional<VisionOutput> out;
    const double end = t + seconds;
    for (; t < end; t += 0.05) {
      autopilot.add(t, autopilot_pose);
      VisionEstimate e;
      e.time_s = t;
      e.pose = vision;
      travelled += vision_speed * 0.05;
      e.pose.position.x += travelled;
      e.velocity.x = vision_speed;
      flow.on_range(t, height);
      flow.on_flow({t, 0.05, 0.0, flow_speed * 0.05 / height, 0.0, 0.0, 0.0, dark ? 0 : 200});
      e.matched_enough = good;
      e.barely_matched = weak;
      e.age_s = age;
      out = gate.on_estimate(e, autopilot, flow);
    }
    return out;
  }
  Pose autopilot_pose{};
  double travelled{0.0};
  double height{1.0};
  bool weak{false};  // only counts while matches are not good
  double age{0.0};   // of the pictures when they have been worked out
  bool dark{false};  // the flow sensor sees nothing
};

}  // namespace

TEST(VisionGate, PassesGoodVisionUnchanged) {
  Bench s;
  const auto out = s.run(2.0, {{1, 2, 3}, from_yaw(0.3)}, true);
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->pose.position.y, 2.0, 1e-12);
  EXPECT_EQ(out->resets, 0);
}

TEST(VisionGate, CutsOffLostVision) {
  Bench s;
  s.run(2.0, {}, true);
  EXPECT_FALSE(s.run(0.6, {}, false));
  EXPECT_FALSE(s.gate.feeding());
}

TEST(VisionGate, ReturnsWithoutAJump) {
  Bench s;
  s.run(2.0, {}, true);
  s.run(1.0, {}, false);
  s.gate.forget();
  // The estimator restarted somewhere else with another heading, while the drone drifted a little.
  s.autopilot_pose = {{4.0, -1.0, 1.2}, from_yaw(1.0)};
  const auto out = s.run(1.5, {{0.5, 0.2, 0.0}, from_yaw(-0.4)}, true);
  ASSERT_TRUE(out);
  EXPECT_EQ(out->resets, 1);
  EXPECT_NEAR(out->pose.position.x, 4.0, 1e-9);
  EXPECT_NEAR(out->pose.position.y, -1.0, 1e-9);
  EXPECT_NEAR(out->pose.position.z, 1.2, 1e-9);
  EXPECT_NEAR(yaw_of(out->pose.attitude), 1.0, 1e-9);
}

TEST(VisionGate, AJumpCutsItOffAtOnce) {
  Bench s;
  s.run(2.0, {}, true);
  EXPECT_FALSE(s.run(0.05, {{1.0, 0, 0}, {}}, true));
}

// The autopilot throws old measurements away, so it is not flying on vision any more, however good that is.
TEST(VisionGate, DoesNotTrustPicturesThatComeTooLate) {
  Bench s;
  s.age = 0.2;
  s.run(2.0, {}, true);
  EXPECT_EQ(s.gate.trust(), Trust::kGood);
  s.age = 0.38;
  s.run(1.0, {}, true);
  EXPECT_EQ(s.gate.trust(), Trust::kShaky);
  s.age = 0.1;
  s.run(1.5, {}, true);
  EXPECT_EQ(s.gate.trust(), Trust::kGood);
}

TEST(VisionGate, SilenceIsNoticed) {
  Bench s;
  s.run(2.0, {}, true);
  EXPECT_EQ(s.gate.on_tick(s.t + 0.7, s.flow), Trust::kLost);
  EXPECT_FALSE(s.gate.feeding());
}

TEST(VisionGate, BelievesMovementThatTheFlowSensorFeelsToo) {
  Bench s;
  s.run(2.0, {}, true);
  s.flow_speed = s.vision_speed = 0.8;
  EXPECT_TRUE(s.run(3.0, {}, true));
}

TEST(VisionGate, CutsOffVisionThatRunsAway) {
  Bench s;
  s.run(2.0, {}, true);
  s.vision_speed = 0.6;
  EXPECT_FALSE(s.run(1.0, {}, true));
  EXPECT_EQ(s.gate.cause(), "disagreement");
}

// This happened at the top of the stairs in building 10: well matched, and up to 0.3 m/s too fast.
TEST(VisionGate, NoticesASlowSlideAndSaysHowFarItWent) {
  Bench s;
  s.run(2.0, {}, true);
  EXPECT_EQ(s.gate.slid_m(), 0.0);
  s.flow_speed = 0.5;
  s.vision_speed = 0.65;
  EXPECT_FALSE(s.run(3.5, {}, true));
  EXPECT_EQ(s.gate.cause(), "disagreement");
  EXPECT_NEAR(s.gate.slid_m(), 0.37, 0.05);
}

TEST(VisionGate, ToleratesTheUsualSmallDifferences) {
  Bench s;
  s.run(2.0, {}, true);
  s.flow_speed = 0.7;
  s.vision_speed = 0.76;  // a flow sensor whose scale is 8% off
  EXPECT_TRUE(s.run(20.0, {}, true));
  EXPECT_EQ(s.gate.slid_m(), 0.0);
}

TEST(VisionGate, DoesNotTakeVisionBackWithAWrongSpeed) {
  Bench s;
  s.run(2.0, {}, true);
  s.run(1.0, {}, false);
  s.vision_speed = 2.0;  // smooth and well matched, but the drone is standing still
  EXPECT_FALSE(s.run(6.0, {}, true));
  EXPECT_FALSE(s.gate.feeding());
}

TEST(VisionGate, KnowsWhatTheDroneCannotDo) {
  Bench s;
  s.run(2.0, {}, true);
  s.flow_speed = s.vision_speed = 5.0;
  EXPECT_FALSE(s.run(0.2, {}, true));
}

TEST(VisionGate, IgnoresVisionAfterTouchdownButNotBeforeTakeoff) {
  Bench s;
  s.height = 0.04;
  EXPECT_TRUE(s.run(2.0, {}, true));
  s.height = 1.0;
  EXPECT_TRUE(s.run(1.0, {}, true));
  s.height = 0.04;
  EXPECT_FALSE(s.run(1.0, {}, true));
  EXPECT_EQ(s.gate.cause(), "touchdown");
  EXPECT_TRUE(s.run(7.0, {}, true));  // ready for the next flight
}

TEST(VisionGate, WeakVisionLeavesLevelMovementToTheFlowSensor) {
  Bench s;
  s.weak = true;
  const double before = s.run(2.0, {}, true)->pose.position.x;
  s.flow_speed = 0.35;
  s.vision_speed = 0.20;
  const auto out = s.run(4.0, {}, false);
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->pose.position.x - before, 1.4, 0.03);
  EXPECT_NEAR(out->velocity.x, 0.35, 0.01);
  EXPECT_EQ(out->resets, 0);
  EXPECT_EQ(s.gate.trust(), Trust::kShaky);
}

TEST(VisionGate, WithoutFlowWeakVisionIsAllThereIs) {
  Bench s;
  s.weak = s.dark = true;
  const double before = s.run(2.0, {}, true)->pose.position.x;
  s.vision_speed = 0.20;
  EXPECT_NEAR(s.run(4.0, {}, false)->pose.position.x - before, 0.8, 0.03);
}

TEST(VisionGate, CarriesOnForAMomentOnFlowAlone) {
  Bench s;
  s.run(2.0, {}, true);
  EXPECT_FALSE(s.run(3.0, {}, false));
  EXPECT_TRUE(s.gate.vision_lost());
  EXPECT_EQ(s.gate.trust(), Trust::kShaky);
  s.run(4.0, {}, false);
  EXPECT_EQ(s.gate.trust(), Trust::kLost);
}

TEST(VisionGate, IsLostAtOnceInTheDark) {
  Bench s;
  s.run(2.0, {}, true);
  s.dark = true;
  s.run(0.6, {}, false);
  EXPECT_EQ(s.gate.trust(), Trust::kLost);
}

// Above the ledge on the operator's chest the range sensor reads 6 cm, and the drone must not lose its position there of all places.
TEST(VisionGate, TheLedgeOfTheDockIsNotTheFloor) {
  for (const bool docking : {true, false}) {
    Bench s;
    s.run(2.0, {}, true);
    s.gate.set_docking(docking);
    s.height = 0.058;
    s.run(3.0, {}, true);
    EXPECT_EQ(s.gate.trust(), docking ? Trust::kGood : Trust::kLost);
    EXPECT_EQ(s.gate.feeding(), docking);
    s.gate.set_docking(false);  // once it sits, or lands beside, everything is as always
    s.height = 0.02;
    s.run(0.2, {}, true);
    EXPECT_EQ(s.gate.cause(), "touchdown");
  }
}

// All there is to track in front of the chest lies on the small board, and the estimator calls itself lost while its position is still right.
// That may only pass as long as the markers are in sight. Without them a drone that looked for its dock once flew 600 m away, sure that it stood still.
TEST(VisionGate, WeakerVisionWillDoOnlyWhileTheMarkersAreInSight) {
  for (const bool markers : {true, false}) {
    Bench s;
    s.run(2.0, {}, true);
    s.gate.set_docking(true);
    s.dark = true;  // the flow sensor sees nothing over the ledge
    for (int i = 0; i < 20; ++i) {
      if (markers) s.gate.see_marker(s.t);
      s.run(0.1, {}, false);
    }
    EXPECT_EQ(s.gate.trust(), markers ? Trust::kShaky : Trust::kLost);
    EXPECT_EQ(s.gate.feeding(), markers);
  }
}

TEST(VisionGate, AJumpIsNoWeakVisionEvenWithMarkers) {
  Bench s;
  s.run(2.0, {}, true);
  s.gate.set_docking(true);
  s.dark = true;
  for (int i = 1; i <= 12; ++i) {
    s.gate.see_marker(s.t);
    s.run(0.05, {{0.1 * i, 0.0, 0.0}, {}}, false);
  }
  EXPECT_EQ(s.gate.trust(), Trust::kLost);
}
