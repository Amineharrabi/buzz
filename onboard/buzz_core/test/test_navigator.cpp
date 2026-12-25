// The navigator flying a simple drone through a made-up two-room building.
#include <gtest/gtest.h>

#include <functional>
#include <optional>

#include "buzz/mission_script.hpp"
#include "world_fixture.hpp"

using namespace buzz;

namespace {

constexpr double kDt = 0.02;

// A drone that follows commands with a short lag, and a depth camera that sees in all directions.
struct Simulation {
  Navigator nav;
  MissionScript script;
  std::vector<buzz::testing::Box> boxes{buzz::testing::two_rooms()};
  std::optional<buzz::testing::Box> glass;  // stops the drone, but is not seen
  bool glass_seen_head_on{false};           // except, if this is set, from straight ahead
  int touches_of_glass{0};
  bool pinned{false};  // always moving a little but never getting anywhere
  bool door_holds{false};  // the same, but only for going through the first door
  VehicleState state;
  Trust trust{Trust::kGood};
  NavCommand command;
  double closest{INFINITY};
  double next_look{0.0};
  double look_every{0.4};  // slower than the real camera, to keep the tests quick
  double charge{1.0};      // of the battery
  double watts{25.0};      // while flying
  bool station{false};     // it is there and talks to the drone
  std::vector<NavPhase> phases;

  explicit Simulation(const std::string& mission) : script(mission) {
    state.position = start;
    state.estimate_valid = true;
  }
  Vec3 start{-2.5, 1.5, 0.05};

  void step() {
    state.time_s += kDt;
    if (state.position.z > 0.3 && state.time_s >= next_look) {
      next_look = state.time_s + look_every;
      std::vector<VoxelMap::Ray> rays;
      for (double pitch = -1.2; pitch <= 1.2; pitch += 0.06) {
        for (double yaw = -3.14; yaw < 3.14; yaw += 0.04) {
          const Vec3 d{std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw), std::sin(pitch)};
          double r = 5.0;
          for (const auto& b : boxes) r = std::min(r, buzz::testing::hit_distance(b, state.position, d));
          if (glass && glass_seen_head_on && std::abs(d.x) > std::cos(0.21)) r = std::min(r, buzz::testing::hit_distance(*glass, state.position, d));
          rays.push_back({state.position + Vec3{d.x * r, d.y * r, d.z * r}, r < 5.0});
        }
      }
      nav.see(state.position, rays);
    }
    if (state.armed) charge -= watts * kDt / 12600.0;
    nav.see_battery(state.time_s, state.armed ? watts : 5.0, charge);
    if (station) nav.hear_station(state.time_s);
    command = nav.update(state, trust);
    script.update(state.time_s, nav);
    if (phases.empty() || phases.back() != command.phase) phases.push_back(command.phase);
    if (command.request_offboard) state.offboard = true;
    if (command.request_arm) state.armed = true;
    if (command.request_land) {
      state.position.z = std::max(0.05, state.position.z - 0.4 * kDt);
      state.landed = state.position.z <= 0.051;
      if (state.landed) state.armed = false;
    } else if (state.armed && command.stream_setpoint) {
      state.landed = false;
      const Vec3 gap = command.reference.position - state.position;
      const double f = std::min(1.0, 4.0 * kDt);
      const Vec3 next = state.position + Vec3{gap.x * f, gap.y * f, gap.z * f};
      const auto touches = [&](const Vec3& p) {
        return glass && p.x > glass->low.x - 0.05 && p.x < glass->high.x + 0.05 && p.y > glass->low.y - 0.05 && p.y < glass->high.y + 0.05;
      };
      const Vec3 before = state.position;
      if (touches(next)) ++touches_of_glass;
      else state.position = next;
      state.velocity = Vec3{(state.position.x - before.x) / kDt, (state.position.y - before.y) / kDt, (state.position.z - before.z) / kDt};
      state.yaw = command.reference.yaw;
      if (pinned) {
        state.position = before;
        state.velocity = {0.2, 0.0, 0.0};
      }
      if (door_holds && before.y > 0.8 && before.y < 1.98 && before.x > -0.6 && before.x < 0.0 && state.position.x > before.x) {
        state.position.x = before.x;
        state.velocity = {0.2, 0.0, 0.0};
      }
    }
    for (std::size_t i = 1; i < boxes.size() && state.position.z > 0.3; ++i) {
      const auto& b = boxes[i];
      const Vec3& p = state.position;
      closest = std::min(closest, norm(Vec3{std::max({b.low.x - p.x, 0.0, p.x - b.high.x}), std::max({b.low.y - p.y, 0.0, p.y - b.high.y}),
                                            std::max({b.low.z - p.z, 0.0, p.z - b.high.z})}));
    }
  }

  bool until(const std::function<bool()>& done, double seconds) {
    for (const double end = state.time_s + seconds; state.time_s < end;) {
      step();
      if (done()) return true;
    }
    return false;
  }
  bool finished() const { return nav.phase() == NavPhase::kDone || nav.phase() == NavPhase::kAborted; }
  bool was_in(NavPhase p) const { return std::find(phases.begin(), phases.end(), p) != phases.end(); }
  double from_home() const { return norm_xy(state.position - start); }
};

}  // namespace

TEST(Navigator, HoversAndLands) {
  Simulation s("launch; hold 5; land");
  ASSERT_TRUE(s.until([&] { return s.finished(); }, 60));
  EXPECT_EQ(s.nav.phase(), NavPhase::kDone);
  EXPECT_LT(s.from_home(), 0.02);
}

TEST(Navigator, StaysOnTheGroundUntilTrackingIsProven) {
  Simulation s("launch; hold 5; land");
  s.trust = Trust::kLost;
  EXPECT_FALSE(s.until([&] { return s.state.armed; }, 20));
  s.trust = Trust::kGood;
  EXPECT_TRUE(s.until([&] { return s.state.armed; }, 10));
}

TEST(Navigator, FliesThroughTheDoorAndBack) {
  Simulation s("launch; go 4.5 -3 0.4; hold 1; home");
  ASSERT_TRUE(s.until([&] { return s.nav.goal_result() == GoalResult::kReached; }, 60));
  EXPECT_LT(norm(s.state.position - (s.start + Vec3{4.5, -3.0, 0.4})), 0.2);
  ASSERT_TRUE(s.until([&] { return s.finished(); }, 60));
  EXPECT_EQ(s.nav.phase(), NavPhase::kDone);
  EXPECT_LT(s.from_home(), 0.2);
  EXPECT_GT(s.closest, 0.08);
}

TEST(Navigator, SaysSoWhenAGoalCannotBeReached) {
  Simulation s("launch; go 20 0 1");
  EXPECT_TRUE(s.until([&] { return s.nav.goal_result() == GoalResult::kUnreachable; }, 60));
  EXPECT_EQ(s.nav.phase(), NavPhase::kIdle);
}

TEST(Navigator, GoalsAreRelativeToTheHeadingAtTakeoff) {
  Simulation s("launch; go 3 0 1");
  s.start = {-2.5, -2.0, 0.05};
  s.state.position = s.start;
  s.state.yaw = 1.5708;
  ASSERT_TRUE(s.until([&] { return s.nav.goal_result() == GoalResult::kReached; }, 60));
  EXPECT_NEAR(s.state.position.x, -2.5, 0.2);
  EXPECT_NEAR(s.state.position.y, 1.0, 0.2);
}

TEST(Navigator, GoesAroundSomethingItCanFeelButNotSee) {
  Simulation s("launch; go 4.5 0 0.4; hold 1; home");
  s.boxes[7] = {{-0.1, 1.95, 0}, {0.1, 2.0, 2.6}};  // a second opening on the left
  s.glass = buzz::testing::Box{{-0.05, 1.05, 0}, {0.05, 1.95, 2.6}};  // the door is glazed
  ASSERT_TRUE(s.until([&] { return s.nav.goal_result() == GoalResult::kReached; }, 90));
  EXPECT_LT(norm(s.state.position - (s.start + Vec3{4.5, 0.0, 0.4})), 0.2);
}

TEST(Navigator, GetsAwayFromGlassItHasTouched) {
  Simulation s("launch; go 4.5 0 0.4; hold 1; home");
  s.boxes[7] = {{-0.1, 1.95, 0}, {0.1, 2.0, 2.6}};
  s.glass = buzz::testing::Box{{-0.05, 1.05, 0}, {0.05, 1.95, 2.6}};
  ASSERT_TRUE(s.until([&] { return s.touches_of_glass > 0; }, 30));
  s.glass_seen_head_on = true;  // now the pane shows up, with the drone right in front of it
  ASSERT_TRUE(s.until([&] { return s.nav.goal_result() == GoalResult::kReached; }, 90));
}

TEST(Navigator, SeesGlassInTimeByFacingEveryOpening) {
  Simulation s("launch; go 4.5 -3 0.4; hold 1; home");
  s.start = {-1.2, -1.5, 0.05};  // the short way to the door runs along the wall and turns in at the last moment
  s.state.position = s.start;
  s.script = MissionScript("launch; go 3 0 0.4; hold 1; home");
  s.boxes[6] = {{-0.1, -1.0, 0}, {0.1, 1.05, 2.6}};  // a second opening at the far right end
  s.boxes.push_back({{-0.1, -3.0, 0}, {0.1, -1.9, 2.6}});
  s.glass = buzz::testing::Box{{-0.05, -1.9, 0}, {0.05, -1.0, 2.6}};  // the nearest one is glazed
  s.glass_seen_head_on = true;
  s.look_every = 0.1;
  ASSERT_TRUE(s.until([&] { return s.nav.goal_result() == GoalResult::kReached; }, 90));
  EXPECT_EQ(s.touches_of_glass, 0);
}

TEST(Navigator, GivesUpWhenOnlyGlassIsLeft) {
  Simulation s("launch; go 4.5 0 0.4; hold 1; home");
  s.glass = buzz::testing::Box{{-0.05, -3.0, 0}, {0.05, 3.0, 2.6}};
  ASSERT_TRUE(s.until([&] { return s.nav.goal_result() == GoalResult::kUnreachable; }, 120));
  ASSERT_TRUE(s.until([&] { return s.finished(); }, 60));
  EXPECT_LT(s.from_home(), 0.2);
}

TEST(Navigator, FindsAnotherWayWhenADoorCloses) {
  Simulation s("launch; go 4.5 0 0.4; hold 1; home");
  s.boxes[7] = {{-0.1, 1.95, 0}, {0.1, 2.0, 2.6}};  // a second opening on the left
  ASSERT_TRUE(s.until([&] { return s.nav.goal_result() == GoalResult::kReached; }, 60));
  s.boxes.push_back({{-0.1, 1.05, 0}, {0.1, 1.95, 2.6}});  // the door falls shut behind the drone
  s.boxes.push_back({{-0.1, 1.9, 0}, {0.1, 2.05, 2.6}});
  s.closest = INFINITY;
  ASSERT_TRUE(s.until([&] { return s.finished(); }, 90));
  EXPECT_LT(s.from_home(), 0.2);
  EXPECT_GT(s.closest, 0.08);
}

TEST(Navigator, LongerLossOfVisionInterruptsButDoesNotEndTheFlight) {
  Simulation s("launch; go 4.5 0 0.4");
  ASSERT_TRUE(s.until([&] { return s.from_home() > 2.0; }, 60));
  s.trust = Trust::kLost;
  ASSERT_TRUE(s.until([&] { return s.nav.phase() == NavPhase::kHolding; }, 0.1));
  EXPECT_EQ(s.command.lamp, 1.0);
  s.until([] { return false; }, 5.0);
  s.trust = Trust::kGood;
  ASSERT_TRUE(s.until([&] { return s.nav.phase() == NavPhase::kIdle; }, 20));
  EXPECT_EQ(s.nav.goal_result(), GoalResult::kInterrupted);
  EXPECT_TRUE(s.nav.go_to({4.5, 0.0, 0.4}));
}

TEST(Navigator, GoesHomeWithoutVisionWhenItStaysAway) {
  Simulation s("launch; go 4.5 -3 0.4");
  ASSERT_TRUE(s.until([&] { return s.from_home() > 3.5; }, 60));
  s.trust = Trust::kLost;
  ASSERT_TRUE(s.until([&] { return s.finished(); }, 120));
  EXPECT_TRUE(s.was_in(NavPhase::kBackingOut));
  EXPECT_TRUE(s.was_in(NavPhase::kReturning));
  EXPECT_LT(s.from_home(), 0.2);
  EXPECT_GT(s.closest, 0.08);
}

TEST(Navigator, DoesNotWaitLongWhenTheWayBackIsBlocked) {
  Simulation s("launch; go 4.5 -3 0.4");
  ASSERT_TRUE(s.until([&] { return s.from_home() > 3.5; }, 60));
  s.trust = Trust::kLost;
  s.pinned = true;
  ASSERT_TRUE(s.until([&] { return s.nav.phase() == NavPhase::kBackingOut; }, 5));
  EXPECT_TRUE(s.until([&] { return s.nav.phase() == NavPhase::kReturning; }, 10));
}

TEST(Navigator, WeakVisionSlowsItDownButDoesNotStopIt) {
  Simulation s("launch; go 4.5 -3 0.4");
  ASSERT_TRUE(s.until([&] { return s.from_home() > 2.0; }, 60));
  s.trust = Trust::kShaky;
  s.until([] { return false; }, 1.5);
  EXPECT_EQ(s.nav.phase(), NavPhase::kGoing);
  EXPECT_LE(norm(s.command.reference.velocity), 0.36);
  EXPECT_TRUE(s.until([&] { return s.nav.goal_result() == GoalResult::kReached; }, 40));
}

TEST(Navigator, LooksAtSomethingWhileVisionIsLost) {
  Simulation s("launch; go 2.0 0.0 0.4; hold 60");
  s.start = {-2.0, -2.5, 0.05};  // 0.5 m from the wall on the right, looking along 2 m of empty room
  s.state.position = s.start;
  s.boxes = {{{-8, -8, -0.2}, {8, 8, 0}}, {{-8, -3.2, 0}, {8, -3, 2.6}}};  // only a floor and that wall
  ASSERT_TRUE(s.until([&] { return s.nav.goal_result() == GoalResult::kReached; }, 60));
  s.trust = Trust::kLost;
  s.until([] { return false; }, 2.0);
  EXPECT_EQ(s.nav.phase(), NavPhase::kHolding);
  EXPECT_LT(s.command.reference.yaw, -0.7);  // turned towards the wall
}

TEST(Navigator, CarriesOnAfterAShortLoss) {
  Simulation s("launch; go 4.5 -3 0.4");
  for (const double metres : {1.0, 2.0, 3.0}) {
    ASSERT_TRUE(s.until([&] { return s.from_home() > metres; }, 60));
    s.trust = Trust::kLost;
    s.until([] { return false; }, 1.0);
    EXPECT_EQ(s.nav.phase(), NavPhase::kHolding);
    s.trust = Trust::kGood;
  }
  EXPECT_TRUE(s.until([&] { return s.nav.goal_result() == GoalResult::kReached; }, 40));
}

TEST(Navigator, FinishesTheClimbAfterAShortLoss) {
  Simulation s("launch; hold 3; land");
  ASSERT_TRUE(s.until([&] { return s.nav.phase() == NavPhase::kClimbing && s.state.position.z > 0.4; }, 20));
  s.trust = Trust::kLost;
  s.until([] { return false; }, 1.0);
  EXPECT_EQ(s.nav.phase(), NavPhase::kHolding);
  s.trust = Trust::kGood;
  ASSERT_TRUE(s.until([&] { return s.nav.phase() == NavPhase::kIdle; }, 10));
  EXPECT_GT(s.state.position.z, 0.9);
  EXPECT_TRUE(s.until([&] { return s.nav.phase() == NavPhase::kDone; }, 20));
}

TEST(Navigator, LandsWhenVisionKeepsFailingInTheClimb) {
  Simulation s("launch; hold 3; land");
  ASSERT_TRUE(s.until([&] { return s.nav.phase() == NavPhase::kClimbing; }, 20));
  for (int i = 0; i < 6 && !s.finished(); ++i) {
    s.trust = Trust::kLost;
    s.until([] { return false; }, 0.5);
    s.trust = Trust::kGood;
    s.until([] { return false; }, 0.3);
  }
  ASSERT_TRUE(s.until([&] { return s.finished(); }, 20));
  EXPECT_EQ(s.nav.phase(), NavPhase::kAborted);
  EXPECT_LT(s.from_home(), 0.1);
}

TEST(Navigator, KeepsTheLampOnWhileArmingInTheDark) {
  Simulation s("launch; hold 3; land");
  s.nav.see_brightness(5.0);
  ASSERT_TRUE(s.until([&] { return s.nav.phase() == NavPhase::kArming; }, 20));
  EXPECT_GT(s.command.lamp, 0.9);
}

TEST(Navigator, DoesNotHoverForeverWhenThePlanDoesNotWork) {
  Simulation s("launch; go 4.5 -3 0.4");
  ASSERT_TRUE(s.until([&] { return s.nav.phase() == NavPhase::kGoing; }, 20));
  s.pinned = true;
  EXPECT_TRUE(s.until([&] { return s.nav.goal_result() == GoalResult::kUnreachable; }, 35));  // after trying three ways, 8 s each
  EXPECT_EQ(s.nav.phase(), NavPhase::kIdle);
}

TEST(Navigator, TriesAnotherWayWhenItGetsNowhere) {
  Simulation s("launch; go 4.5 0 0.4; hold 1; home");
  s.boxes[7] = {{-0.1, 1.95, 0}, {0.1, 2.0, 2.6}};  // a second opening on the left
  s.door_holds = true;
  s.until([&] { return s.nav.goal_result() == GoalResult::kUnreachable || s.nav.goal_result() == GoalResult::kReached; }, 90);
  EXPECT_EQ(s.nav.goal_result(), GoalResult::kReached);
}

TEST(Navigator, StopsTryingAfterManyLosses) {
  Simulation s("launch; go 4.5 -3 0.4");
  ASSERT_TRUE(s.until([&] { return s.from_home() > 1.5; }, 60));
  for (int i = 0; i < 4; ++i) {
    s.trust = Trust::kLost;
    s.until([] { return false; }, 0.5);
    s.trust = Trust::kGood;
    s.until([] { return false; }, 0.5);
  }
  EXPECT_EQ(s.nav.goal_result(), GoalResult::kInterrupted);
}

TEST(Navigator, LandsWhenNothingIsLeftToHoldOn) {
  Simulation s("launch; go 4.5 0 0.4");
  ASSERT_TRUE(s.until([&] { return s.from_home() > 1.0; }, 60));
  s.trust = Trust::kLost;
  s.state.estimate_valid = false;
  s.step();
  EXPECT_TRUE(s.command.velocity_only);
  ASSERT_TRUE(s.until([&] { return s.nav.phase() == NavPhase::kLanding; }, 3.0));
  EXPECT_FALSE(s.command.reason.empty());
}

TEST(Navigator, LandsAtOnceWhenNothingMeasuresMovement) {
  Simulation s("launch; go 4.5 0 0.4");
  ASSERT_TRUE(s.until([&] { return s.from_home() > 1.0; }, 60));
  s.trust = Trust::kLost;
  s.state.flow_works = false;  // the autopilot still calls its position valid
  ASSERT_TRUE(s.until([&] { return s.nav.phase() == NavPhase::kLanding; }, 1.2));
  EXPECT_FALSE(s.command.reason.empty());
}

TEST(Navigator, CarriesOnHomeIfItFindsItselfAgainWhileLanding) {
  Simulation s("launch; go 4.5 -3 1.6");
  ASSERT_TRUE(s.until([&] { return s.from_home() > 3.5; }, 60));
  s.trust = Trust::kLost;
  s.state.flow_works = false;
  ASSERT_TRUE(s.until([&] { return s.nav.phase() == NavPhase::kLanding; }, 2.0));
  s.until([] { return false; }, 0.5);
  s.state.flow_works = true;  // closer to the floor, but vision stays away
  ASSERT_TRUE(s.until([&] { return s.finished(); }, 90));
  EXPECT_EQ(s.nav.phase(), NavPhase::kDone);
  EXPECT_EQ(s.nav.home_cause(), HomeCause::kVision);
  EXPECT_LT(s.from_home(), 0.2);
}

// The autopilot says it knows its position again, but after so long it can be metres off.
TEST(Navigator, LandsAfterALongBlindMomentEvenIfThePositionComesBack) {
  Simulation s("launch; go 4.5 -3 2.2");
  ASSERT_TRUE(s.until([&] { return s.from_home() > 3.5 && s.state.position.z > 2.0; }, 60));
  s.trust = Trust::kLost;
  s.state.flow_works = false;
  s.until([] { return false; }, 4.5);
  s.trust = Trust::kGood;
  s.state.flow_works = true;
  ASSERT_TRUE(s.until([&] { return s.finished(); }, 20));
  EXPECT_EQ(s.nav.phase(), NavPhase::kAborted);
}

TEST(Navigator, LooksAroundSafelyAtTheEdgeOfItsMap) {
  Simulation s("launch; go 13.5 0 1");  // the map ends at 14 m, and it looks 3 m around when vision is lost
  s.boxes = {{{-20, -20, -0.2}, {30, 20, 0}}};
  ASSERT_TRUE(s.until([&] { return s.from_home() > 12.5; }, 60));
  s.trust = Trust::kLost;
  EXPECT_FALSE(s.until([&] { return s.finished(); }, 3.0));
  EXPECT_TRUE(s.was_in(NavPhase::kHolding));
}

TEST(Navigator, DoesNotTakeOffAgainAfterLandingBlind) {
  Simulation s("launch; go 4.5 -3 0.4");
  ASSERT_TRUE(s.until([&] { return s.from_home() > 3.5; }, 60));
  s.trust = Trust::kLost;
  s.state.flow_works = false;
  ASSERT_TRUE(s.until([&] { return s.nav.phase() == NavPhase::kLanding && s.state.position.z < 0.35; }, 20.0));
  s.trust = Trust::kGood;
  s.state.flow_works = true;
  ASSERT_TRUE(s.until([&] { return s.finished(); }, 20));
  EXPECT_EQ(s.nav.phase(), NavPhase::kAborted);
}

TEST(Navigator, ComesHomeOnAFlowSensorWithGaps) {
  for (const double gap_s : {0.1, 0.8}) {
    Simulation s("launch; go 4.5 -3 0.4");
    ASSERT_TRUE(s.until([&] { return s.from_home() > 3.5; }, 60));
    s.trust = Trust::kLost;
    ASSERT_TRUE(s.until([&] {
      s.state.flow_works = std::fmod(s.state.time_s, 3.0) > gap_s;
      return s.finished();
    }, 90)) << "with gaps of " << gap_s << " s";
    EXPECT_LT(s.from_home(), 0.2);
  }
}

TEST(Navigator, CarriesOnIfTheLampBringsVisionBack) {
  Simulation s("launch; go 4.5 0 0.4");
  ASSERT_TRUE(s.until([&] { return s.from_home() > 1.0; }, 60));
  s.trust = Trust::kLost;
  s.state.flow_works = false;
  s.until([] { return false; }, 0.7);
  EXPECT_EQ(s.command.lamp, 1.0);
  s.trust = Trust::kGood;
  s.state.flow_works = true;
  EXPECT_TRUE(s.until([&] { return s.nav.goal_result() == GoalResult::kReached; }, 60));
}

TEST(Navigator, DoesNotTakeOffWhileThePositionWanders) {
  Simulation s("launch; hold 5; land");
  s.until([&] {
    s.state.position.x += 0.3 * kDt;  // vision says it is fine, but the drone stands on the floor
    return false;
  }, 15.0);
  EXPECT_FALSE(s.was_in(NavPhase::kClimbing));
  EXPECT_FALSE(s.state.armed);
  EXPECT_TRUE(s.until([&] { return s.nav.phase() == NavPhase::kIdle; }, 15));  // once it stands still
}

TEST(Navigator, LandsIfThePositionRunsAwayDuringTakeoff) {
  Simulation s("launch; hold 60");
  ASSERT_TRUE(s.until([&] { return s.nav.phase() == NavPhase::kClimbing; }, 30));
  s.state.position.x += 0.8;
  s.step();
  EXPECT_EQ(s.nav.phase(), NavPhase::kLanding);
}

TEST(Navigator, LampFollowsTheLight) {
  Simulation s("launch; hold 60");
  ASSERT_TRUE(s.until([&] { return s.nav.phase() == NavPhase::kIdle; }, 30));
  EXPECT_EQ(s.command.lamp, 0.0);
  s.nav.see_brightness(20.0);
  s.until([] { return false; }, 2.0);
  EXPECT_EQ(s.command.lamp, 1.0);
}

TEST(Navigator, RefusesGoalsOnTheWayHome) {
  Simulation s("launch; go 4.5 0 0.4; home");
  ASSERT_TRUE(s.until([&] { return s.nav.phase() == NavPhase::kReturning; }, 60));
  EXPECT_FALSE(s.nav.go_to({1, 0, 1}));
}

TEST(Navigator, TurnsBackWhileThereIsStillEnoughBattery) {
  Simulation s("launch; go 4.5 -3 0.4; hold 500; home");
  s.charge = 0.7;
  ASSERT_TRUE(s.until([&] { return s.nav.goal_result() == GoalResult::kReached; }, 60));
  ASSERT_TRUE(s.until([&] { return s.nav.phase() == NavPhase::kReturning; }, 400));
  EXPECT_EQ(s.nav.home_cause(), HomeCause::kBattery);
  EXPECT_FALSE(s.nav.resume());
  EXPECT_FALSE(s.nav.go_to({4.5, -3, 0.4}));
  ASSERT_TRUE(s.until([&] { return s.finished(); }, 90));
  EXPECT_EQ(s.nav.phase(), NavPhase::kDone);
  EXPECT_LT(s.from_home(), 0.2);
  EXPECT_GT(s.charge, 0.20);
  EXPECT_LT(s.charge, 0.35);  // and it does not waste half of the battery either
}

TEST(Navigator, ComesHomeWhenACellFails) {
  Simulation s("launch; go 4.5 -3 0.4; hold 500; home");
  ASSERT_TRUE(s.until([&] { return s.state.position.x > 0.5; }, 60));
  s.charge = 0.35;
  ASSERT_TRUE(s.until([&] { return s.finished(); }, 60));
  EXPECT_EQ(s.nav.home_cause(), HomeCause::kBattery);
  EXPECT_LT(s.from_home(), 0.2);
  EXPECT_GT(s.charge, 0.20);
}

TEST(Navigator, LandsBeforeTheBatteryDies) {
  Simulation s("launch; go 4.5 -3 0.4; hold 500; home");
  ASSERT_TRUE(s.until([&] { return s.nav.goal_result() == GoalResult::kReached; }, 60));
  s.charge = 0.085;
  ASSERT_TRUE(s.until([&] { return s.finished(); }, 30));
  EXPECT_EQ(s.nav.phase(), NavPhase::kAborted);
  EXPECT_GT(s.charge, 0.04);
}

TEST(Navigator, RecallCanBeCancelled) {
  Simulation s("launch; go 4.5 -3 0.4; hold 500; home");
  ASSERT_TRUE(s.until([&] { return s.state.position.x > 0.0; }, 60));
  EXPECT_FALSE(s.nav.resume());
  EXPECT_TRUE(s.nav.go_home());
  EXPECT_FALSE(s.nav.go_to({4.5, -3, 0.4}));
  s.until([] { return false; }, 1.0);
  EXPECT_TRUE(s.nav.resume());
  EXPECT_EQ(s.nav.home_cause(), HomeCause::kNone);
  EXPECT_TRUE(s.nav.go_to({4.5, -3, 0.4}));
  EXPECT_TRUE(s.until([&] { return s.nav.goal_result() == GoalResult::kReached; }, 60));
}

TEST(Navigator, ComesHomeAloneWhenTheLinkIsLost) {
  Simulation s("launch; go 4.5 -3 0.4; hold 500; home");
  s.station = true;
  ASSERT_TRUE(s.until([&] { return s.nav.goal_result() == GoalResult::kReached; }, 60));
  s.station = false;
  s.until([] { return false; }, 5.0);
  EXPECT_EQ(s.nav.phase(), NavPhase::kIdle);  // a short silence is normal between thick walls
  ASSERT_TRUE(s.until([&] { return s.finished(); }, 60));
  EXPECT_EQ(s.nav.home_cause(), HomeCause::kLinkLost);
  EXPECT_LT(s.from_home(), 0.2);
}

TEST(Navigator, RecallCountsAlsoOnTheWayHomeAfterALostLink) {
  Simulation s("launch; go 4.5 -3 0.4; hold 500; home");
  s.station = true;
  ASSERT_TRUE(s.until([&] { return s.nav.goal_result() == GoalResult::kReached; }, 60));
  s.station = false;
  ASSERT_TRUE(s.until([&] { return s.nav.home_cause() == HomeCause::kLinkLost; }, 20));
  EXPECT_TRUE(s.nav.go_home());
  EXPECT_EQ(s.nav.home_cause(), HomeCause::kAsked);  // so the station does not send it exploring again
  EXPECT_EQ(s.nav.phase(), NavPhase::kReturning);
}

TEST(Navigator, WithoutAStationSilenceIsNormal) {
  Simulation s("launch; hold 30; land");
  ASSERT_TRUE(s.until([&] { return s.finished(); }, 60));
  EXPECT_EQ(s.nav.home_cause(), HomeCause::kNone);
}

TEST(Navigator, LooksWhereItWasAskedTo) {
  Simulation s("launch");
  ASSERT_TRUE(s.until([&] { return s.nav.phase() == NavPhase::kIdle; }, 30));
  ASSERT_TRUE(s.nav.fly_to({-1.5, 1.5, 1.2}, -2.0));
  ASSERT_TRUE(s.until([&] { return s.nav.goal_result() == GoalResult::kReached; }, 30));
  EXPECT_NEAR(s.state.yaw, -2.0, 0.2);
  EXPECT_NEAR(s.state.position.x, -1.5, 0.15);
}

TEST(Navigator, LandsOnlyWhenTheBatteryRunsLowIfThereIsNoWayHome) {
  Simulation s("launch; go 4.5 0 0.4; hold 1; home");
  ASSERT_TRUE(s.until([&] { return s.nav.goal_result() == GoalResult::kReached; }, 60));
  s.boxes.push_back({{-0.1, 1.05, 0}, {0.1, 1.95, 2.6}});  // the only door falls shut
  s.charge = 0.5;
  s.closest = INFINITY;
  ASSERT_TRUE(s.until([&] { return s.finished(); }, 300));
  EXPECT_EQ(s.nav.phase(), NavPhase::kAborted);
  EXPECT_LT(s.charge, 0.25);  // it kept looking for as long as it could
  EXPECT_GE(s.charge, 0.20);  // but landed before the reserve was touched
  EXPECT_GT(s.closest, 0.05);
}

TEST(Navigator, SqueezesThroughOnTheWayHomeButNotOnTheWayOut) {
  // The door is 0.9 m wide. Now only 0.44 m of it are left, which the drone fits through but would not choose to.
  const std::vector<buzz::testing::Box> narrower{{{-0.1, 1.05, 0}, {0.1, 1.28, 2.6}}, {{-0.1, 1.72, 0}, {0.1, 1.95, 2.6}}};
  Simulation back("launch; go 4.5 0 0.4; hold 1; home");
  ASSERT_TRUE(back.until([&] { return back.nav.goal_result() == GoalResult::kReached; }, 60));
  back.boxes.insert(back.boxes.end(), narrower.begin(), narrower.end());
  ASSERT_TRUE(back.until([&] { return back.finished(); }, 120));
  EXPECT_EQ(back.nav.phase(), NavPhase::kDone);
  EXPECT_LT(back.from_home(), 0.3);
  EXPECT_GT(back.closest, 0.055);

  Simulation out("launch; go 4.5 0 0.4; hold 1; home");
  out.boxes.insert(out.boxes.end(), narrower.begin(), narrower.end());
  EXPECT_TRUE(out.until([&] { return out.nav.goal_result() == GoalResult::kUnreachable; }, 60));
}

TEST(MissionScript, RejectsNonsense) {
  EXPECT_THROW(MissionScript("launch; dance"), std::invalid_argument);
  EXPECT_THROW(MissionScript("go 1 2"), std::invalid_argument);
}
