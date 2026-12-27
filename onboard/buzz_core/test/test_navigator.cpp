// The navigator flying a simple drone through a made-up two-room building.
#include <gtest/gtest.h>

#include <algorithm>
#include <deque>
#include <functional>
#include <optional>

#include "buzz/mission_script.hpp"
#include "world_fixture.hpp"

using namespace buzz;

namespace {

constexpr double kDt = 0.02;

double distance(const buzz::testing::Box& b, const Vec3& p) {
  return norm(Vec3{std::max({b.low.x - p.x, 0.0, p.x - b.high.x}), std::max({b.low.y - p.y, 0.0, p.y - b.high.y}), std::max({b.low.z - p.z, 0.0, p.z - b.high.z})});
}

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
  std::vector<buzz::testing::Box> people;  // the camera sees them as well
  bool acts_on_pictures{false};  // like the real pilot, which also decides after every depth picture, with the state it already had
  double spin_up_s{0.0};         // so long after it has been armed, the propellers do not lift it yet. PX4 takes 1.3 s
  double armed_since{-1.0};
  double lag_s{0.0};             // 0: the simple drone below. Else one that flies like PX4 and follows a moving setpoint this late
  Vec3 drift{};                  // of the drone's own position, away from the true one
  std::vector<NavPhase> phases;

  explicit Simulation(const std::string& mission) : script(mission) {
    state.position = start;
    state.estimate_valid = true;
  }
  Vec3 start{-2.5, 1.5, 0.05};

  void look() {
    if (state.position.z > 0.3 && state.time_s >= next_look) {
      next_look = state.time_s + look_every;
      std::vector<VoxelMap::Ray> rays;
      for (double pitch = -1.2; pitch <= 1.2; pitch += 0.06) {
        for (double yaw = -3.14; yaw < 3.14; yaw += 0.04) {
          const Vec3 d{std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw), std::sin(pitch)};
          double r = 5.0;
          for (const auto& b : boxes) r = std::min(r, buzz::testing::hit_distance(b, state.position, d));
          for (const auto& b : people) r = std::min(r, buzz::testing::hit_distance(b, state.position, d));
          if (glass && glass_seen_head_on && std::abs(d.x) > std::cos(0.21)) r = std::min(r, buzz::testing::hit_distance(*glass, state.position, d));
          rays.push_back({state.position + drift + Vec3{d.x * r, d.y * r, d.z * r}, r < 5.0});
        }
      }
      nav.see(state.position + drift, rays);
      if (acts_on_pictures && state.time_s > 0.0) command = nav.update(believed(), trust);
    }
  }
  VehicleState believed() const {
    VehicleState out = state;
    out.position = state.position + drift;
    return out;
  }

  // The cascade of PX4 with the gains of config/airframes, as in test_docking.cpp.
  void fly_like_px4() {
    constexpr double kGain = 1.5, kSpeedGain = 3.0, kFastest = 1.5, kHardest = 4.0, kTilting = 0.12, kTurning = 4.0;
    const Vec3 gap = command.reference.position - drift - state.position, ahead = command.reference.velocity;
    const double heeds = 1.0 - lag_s * kGain;
    Vec3 wanted = command.velocity_only ? ahead : Vec3{kGain * gap.x + heeds * ahead.x, kGain * gap.y + heeds * ahead.y, 2.0 * gap.z};
    if (const double fast = norm_xy(wanted); fast > kFastest) wanted = {wanted.x * kFastest / fast, wanted.y * kFastest / fast, wanted.z};
    Vec3 push{kSpeedGain * (wanted.x - state.velocity.x), kSpeedGain * (wanted.y - state.velocity.y), 6.0 * (wanted.z - state.velocity.z)};
    if (const double hard = norm_xy(push); hard > kHardest) push = {push.x * kHardest / hard, push.y * kHardest / hard, push.z};
    const double f = kDt / kTilting;
    thrust = thrust + Vec3{f * (push.x - thrust.x), f * (push.y - thrust.y), f * (push.z - thrust.z)};
    state.velocity = state.velocity + Vec3{thrust.x * kDt, thrust.y * kDt, thrust.z * kDt};
    state.position = state.position + Vec3{state.velocity.x * kDt, state.velocity.y * kDt, state.velocity.z * kDt};
    state.yaw = wrap_angle(state.yaw + std::clamp(wrap_angle(command.reference.yaw - state.yaw) * kDt / 0.2, -kTurning * kDt, kTurning * kDt));
  }
  Vec3 thrust{};

  void step() {
    if (acts_on_pictures) look();
    state.time_s += kDt;
    if (!acts_on_pictures) look();
    if (state.armed) charge -= watts * kDt / 12600.0;
    nav.see_battery(state.time_s, state.armed ? watts : 5.0, charge);
    if (station) nav.hear_station(state.time_s);
    command = nav.update(believed(), trust);
    script.update(state.time_s, nav);
    if (phases.empty() || phases.back() != command.phase) phases.push_back(command.phase);
    if (command.request_offboard) state.offboard = true;
    if (command.request_arm) {
      if (!state.armed) armed_since = state.time_s;
      state.armed = true;
    }
    if (command.request_land) {
      state.position.z = std::max(0.05, state.position.z - 0.4 * kDt);
      state.landed = state.position.z <= 0.051;
      if (state.landed) state.armed = false;
    } else if (state.armed && command.stream_setpoint && state.time_s < armed_since + spin_up_s) {
      state.landed = false;
    } else if (state.armed && command.stream_setpoint && lag_s > 0.0) {
      state.landed = false;
      fly_like_px4();
    } else if (state.armed && command.stream_setpoint) {
      state.landed = false;
      const Vec3 gap = command.reference.position - drift - state.position, blind = command.reference.velocity;
      const double f = std::min(1.0, 4.0 * kDt);
      const Vec3 next = state.position + (command.velocity_only ? Vec3{blind.x * kDt, blind.y * kDt, blind.z * kDt} : Vec3{gap.x * f, gap.y * f, gap.z * f});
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
    for (std::size_t i = 1; i < boxes.size() && state.position.z > 0.3; ++i) closest = std::min(closest, distance(boxes[i], state.position));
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

namespace {

// An operator with a dock on the chest. They walk along places, and the drone sees perfect markers when it looks at them from the front.
struct Operator {
  std::vector<Vec3> way;     // of the dock
  double speed{0.8}, yaw{0.0}, radio_until{1e9};
  double acceleration{INFINITY}, starts_at{0.0};
  double pace{0.0};          // now
  std::optional<double> faces{};  // turns this way once they stand
  bool readable{true};       // the markers
  double news_late{0.0};     // on the radio
  std::deque<std::pair<double, DockPlace>> on_the_air{};
  std::size_t leg{0};
  Vec3 at{}, velocity{};
  double stood_since{0.0}, next_news{0.0}, next_picture{0.0};
  std::vector<Vec3> steps{};
  double closest_walking{INFINITY};
  double closest_body{INFINITY};  // between the middle of the drone and anything but the ledge, in flight and not docking

  explicit Operator(const Vec3& start) : at(start) { steps.push_back(start); }
  bool walking() const { return leg < way.size(); }
  // Torso, head and legs, as in sim/person/body.py. Boxes along the axes that hold them, whatever way they face.
  std::vector<buzz::testing::Box> body() const {
    const double c = std::abs(std::cos(yaw)), n = std::abs(std::sin(yaw)), x = at.x - 0.24 * std::cos(yaw), y = at.y - 0.24 * std::sin(yaw);
    const auto box = [&](double deep, double wide, double low, double high) {
      const double half_x = (c * deep + n * wide) / 2, half_y = (n * deep + c * wide) / 2, floor = at.z - 1.35;
      return buzz::testing::Box{{x - half_x, y - half_y, floor + low}, {x + half_x, y + half_y, floor + high}};
    };
    return {box(0.24, 0.45, 0.85, 1.50), box(0.20, 0.16, 1.52, 1.80), box(0.13, 0.33, 0.0, 0.85)};
  }

  void step(Simulation& s) {
    velocity = {};
    if (walking() && s.state.time_s >= starts_at) {
      const Vec3 to = way[leg] - at;
      const double left = norm(to);
      pace = std::min(speed, pace + acceleration * kDt);
      if (left < pace * kDt) {
        ++leg;
      } else {
        velocity = {pace * to.x / left, pace * to.y / left, 0.0};
        at = at + Vec3{velocity.x * kDt, velocity.y * kDt, 0.0};
        yaw = std::atan2(to.y, to.x);
      }
      stood_since = s.state.time_s;
      if (norm(at - steps.back()) > 0.5) steps.push_back(at);
      if (s.state.armed && s.state.time_s > 25.0) closest_walking = std::min(closest_walking, norm_xy(at - s.state.position));
    } else {
      pace = 0.0;
      if (faces && !walking()) {
        const double turn = wrap_angle(*faces - yaw);
        yaw = wrap_angle(yaw + std::clamp(turn, -1.5 * kDt, 1.5 * kDt));
        if (std::abs(turn) > 0.01) stood_since = s.state.time_s;
      }
    }
    const NavPhase phase = s.nav.phase();
    if (phase == NavPhase::kIdle || phase == NavPhase::kGoing || phase == NavPhase::kReturning || phase == NavPhase::kFollowing || phase == NavPhase::kHolding || phase == NavPhase::kBackingOut) {
      for (const auto& b : body()) closest_body = std::min(closest_body, distance(b, s.state.position));
    }
    if (s.state.time_s >= next_news && s.state.time_s < radio_until) {
      next_news = s.state.time_s + 0.2;
      on_the_air.push_back({s.state.time_s + news_late, {s.state.time_s, at + s.drift, yaw, velocity, 0.1, s.state.time_s - stood_since > 1.5}});
      while (s.nav.next_step() < steps.size() && s.nav.see_step(s.nav.next_step(), steps[s.nav.next_step()])) {}
    }
    for (; !on_the_air.empty() && on_the_air.front().first <= s.state.time_s; on_the_air.pop_front()) s.nav.see_operator(on_the_air.front().second);
    if (readable && s.state.time_s >= next_picture) {
      next_picture = s.state.time_s + 0.1;
      for (const DockMarker& marker : DockConfig{}.estimate.markers) {
        const Vec3 place = at + rotate(from_yaw(yaw), marker.place);
        const Vec3 seen = rotate(from_yaw(-s.state.yaw), place - s.state.position);
        const bool in_view = seen.x > 0.08 && std::abs(seen.y) < 0.9 * seen.x && std::abs(seen.z) < 0.55 * seen.x && std::cos(wrap_angle(s.state.yaw - yaw)) < -0.5;
        if (in_view && marker.side_m * 343 / seen.x > 25) s.nav.see_marker({s.state.time_s, marker.id, seen, from_yaw(wrap_angle(yaw - s.state.yaw))}, s.state);
      }
    }
  }
};

struct WithOperator : Simulation {
  bool body_is_seen{false};  // by the depth camera
  Operator person;
  explicit WithOperator(const std::string& mission, NavConfig config = dock_start()) : Simulation(mission), person({-2.5, 1.5, 1.35}) {
    nav = Navigator(config);
    start = state.position = person.at;
    station = true;
  }
  static NavConfig dock_start() {
    NavConfig c;
    c.dock_height_m = 1.35;
    return c;
  }
  void both() {
    person.step(*this);
    if (body_is_seen) people = person.body();
    step();
    if (command.request_stop) state.armed = false;
  }
  bool run(const std::function<bool()>& done, double seconds) {
    for (const double end = state.time_s + seconds; state.time_s < end;) {
      both();
      if (done()) return true;
    }
    return false;
  }
};

}  // namespace

TEST(Navigator, StartsFromTheDockAndDocksAgain) {
  WithOperator s("launch; go 1.5 0 -0.3; hold 2; home");
  ASSERT_TRUE(s.run([&] { return s.nav.phase() == NavPhase::kIdle; }, 30));
  EXPECT_NEAR(s.state.position.x, s.start.x + 0.8, 0.1);  // clear of the operator before anything else
  ASSERT_TRUE(s.run([&] { return s.finished(); }, 120));
  EXPECT_EQ(s.nav.phase(), NavPhase::kDone);
  EXPECT_TRUE(s.nav.docked());
  EXPECT_LT(norm(s.state.position - s.person.at), 0.02);
}

// The first launch from the dock in the full simulator was broken off, because the setpoint had left without the drone.
TEST(Navigator, WaitsInTheDockUntilThePropellersLiftIt) {
  WithOperator s("launch; hold 2; home");
  s.spin_up_s = 2.0;
  double pulled = 0.0;
  ASSERT_TRUE(s.run([&] {
    if (s.nav.phase() == NavPhase::kClimbing && s.state.position.z < s.start.z + 0.03) pulled = std::max(pulled, norm_xy(s.command.reference.position - (s.start - s.drift)));
    return s.nav.phase() == NavPhase::kIdle;
  }, 30)) << s.command.reason;
  EXPECT_LT(pulled, 0.02);  // nothing drags it sideways while it sits between the guides
  EXPECT_NEAR(s.state.position.x, s.start.x + 0.8, 0.1);
}

// It used to shine at full power as soon as vision got weaker, right in front of the bright board, and lost the markers.
TEST(Navigator, DoesNotBlindItsCamerasWhileItDocks) {
  WithOperator s("launch; hold 2; home");
  double brightest = 0.0, furthest_out = 0.0;
  ASSERT_TRUE(s.run([&] {
    const bool docking = s.nav.phase() == NavPhase::kDocking;
    s.trust = docking && s.state.time_s > 25.0 ? Trust::kShaky : Trust::kGood;
    s.nav.see_brightness(90.0);  // dust makes every picture bright
    if (docking && s.nav.docking().offset().x < 0.05) brightest = std::max(brightest, s.command.lamp);
    if (docking && s.nav.docking().offset().x > 0.4) furthest_out = std::max(furthest_out, s.command.lamp);
    return s.finished();
  }, 120));
  EXPECT_TRUE(s.nav.docked());
  EXPECT_LE(brightest, 0.35);
  EXPECT_GT(furthest_out, 0.9);  // there it needs all of it
}

TEST(Navigator, FindsTheOperatorWhereTheyHaveWalkedTo) {
  WithOperator s("launch; go 1.0 0 -0.3; hold 12; home");
  s.person.way = {{-2.5, 1.2, 1.35}, {2.0, 1.4, 1.35}, {2.0, -1.5, 1.35}};  // through the door, out of sight
  ASSERT_TRUE(s.run([&] { return s.finished(); }, 180));
  EXPECT_TRUE(s.nav.docked());
  EXPECT_LT(norm(s.state.position - s.person.at), 0.02);
  EXPECT_TRUE(s.was_in(NavPhase::kFollowing));
  EXPECT_GT(s.person.closest_walking, 0.5);
}

TEST(Navigator, NeverDocksOnSomebodyWhoWalks) {
  WithOperator s("launch; go 1.0 0 -0.3; hold 2; home");
  s.person.speed = 0.6;
  for (int i = 0; i < 20; ++i) s.person.way.insert(s.person.way.end(), {{-0.8, 1.2, 1.35}, {-2.5, 1.2, 1.35}});
  double met = INFINITY, longest = 0.0, away_since = 0.0;
  s.run([&] {
    const double d = norm_xy(s.state.position - s.person.at);
    met = std::min(met, d);
    if (d < 1.5 || !s.was_in(NavPhase::kFollowing)) away_since = s.state.time_s;
    longest = std::max(longest, s.state.time_s - away_since);
    return !s.person.walking();
  }, 80);
  EXPECT_FALSE(s.was_in(NavPhase::kDocking));
  EXPECT_LT(met, 1.5);
  EXPECT_GT(s.person.closest_walking, 0.4);
  EXPECT_LT(longest, 5.0);
}

TEST(Navigator, WithoutARadioItWaitsWhereTheOperatorWasAndLands) {
  WithOperator s("launch; go 1.5 0 -0.3; hold 500; home");
  ASSERT_TRUE(s.run([&] { return s.nav.goal_result() == GoalResult::kReached; }, 60));
  s.station = false;
  s.person.radio_until = 0.0;
  ASSERT_TRUE(s.run([&] { return s.finished(); }, 120));
  EXPECT_EQ(s.nav.home_cause(), HomeCause::kLinkLost);
  EXPECT_FALSE(s.nav.docked());
  EXPECT_LT(norm_xy(s.state.position - s.person.at), 1.5);
  EXPECT_GT(norm_xy(s.state.position - s.person.at), 0.6);
}

namespace {

// The drone hovers in front of somebody who has just stood still, out of doors or in a straight corridor. They may be about to walk.
struct MeetsWalker : WithOperator {
  explicit MeetsWalker(double corridor_m, double speed) : WithOperator("launch; go 2.2 0 0.1; hold 0.5; home", never_docks()) {
    boxes = {{{-20, -20, -0.2}, {20, 20, 0}}};
    if (corridor_m > 0.0) {
      boxes.push_back({{-20, 1.5 + corridor_m / 2, 0}, {20, 1.7 + corridor_m / 2, 2.6}});
      boxes.push_back({{-20, 1.3 - corridor_m / 2, 0}, {20, 1.5 - corridor_m / 2, 2.6}});
    }
    body_is_seen = acts_on_pictures = true;
    look_every = 1.0 / 15;  // as in the real pilot. With fewer pictures the drone finds more room free than it has
    lag_s = 0.5;
    person.news_late = 0.05;
    person.acceleration = 0.8;
    person.speed = speed;
  }
  static NavConfig never_docks() {
    NavConfig c = dock_start();
    c.meeting.sure_m = 0.0;
    return c;
  }
  bool meets() {
    return run([&] { return nav.phase() == NavPhase::kFollowing && norm(state.velocity) < 0.05 && norm(state.position - person.at) < 1.35; }, 60);
  }
  // They walk this way for so long. Returns how far away the drone was at most.
  double walk(double angle, double seconds) {
    double most = 0.0;
    person.way = {person.at + Vec3{30 * std::cos(angle), 30 * std::sin(angle), 0.0}};
    person.closest_body = INFINITY;
    run([&] {
      most = std::max(most, norm_xy(state.position - person.at));
      return false;
    }, seconds);
    return most;
  }
};

constexpr double kHull = 0.07;  // from the middle of the drone to the corner of its guards

}  // namespace

TEST(Navigator, GivesWayToSomebodyWhoWalksIntoIt) {
  for (const double corridor : {0.0, 2.0, 1.4}) {
    MeetsWalker s(corridor, 1.0);
    ASSERT_TRUE(s.meets()) << corridor;
    s.walk(0.0, 7.0);
    EXPECT_GT(s.person.closest_body, kHull + 0.08) << "corridor " << corridor;
    EXPECT_GT(s.closest, kHull) << "corridor " << corridor;
  }
}

TEST(Navigator, KeepsUpWithSomebodyWhoWalksAway) {
  MeetsWalker s(1.4, 1.0);
  ASSERT_TRUE(s.meets());
  EXPECT_LT(s.walk(3.14159, 9.0), 2.8);
  EXPECT_LT(norm_xy(s.state.position - s.person.at), 1.75);
  // They stop from one moment to the next. Nobody can do that, so this is the worst case.
  s.person.way.clear();
  s.run([] { return false; }, 1.5);
  EXPECT_GT(s.person.closest_body, kHull + 0.1);
}

// Two hands of a hovering drone are not enough to push it away: it has to go by itself, also when it is not coming home.
TEST(Navigator, StepsAsideWhileItHoversOrFliesToAGoal) {
  for (const char* mission : {"launch; go 1.4 0 0.05; hold 500", "launch; go 6 0 0.05; hold 500"}) {
    WithOperator s(mission);
    s.boxes = {{{-20, -20, -0.2}, {20, 20, 0}}};
    s.body_is_seen = s.acts_on_pictures = true;
    s.look_every = 0.2;
    s.lag_s = 0.5;
    ASSERT_TRUE(s.run([&] { return s.nav.goal_result() == GoalResult::kActive; }, 30));
    ASSERT_TRUE(s.run([&] { return s.state.position.x > s.start.x + 1.2; }, 30));
    s.person.speed = 0.8;
    s.person.acceleration = 0.8;
    s.person.way = {s.person.at + Vec3{12, 0, 0}};
    s.run([] { return false; }, 9.0);
    EXPECT_GT(s.person.closest_body, kHull + 0.08) << mission;
    EXPECT_FALSE(s.was_in(NavPhase::kReturning)) << mission;
  }
}

// The way home follows their steps, so it ends behind them, and a body stands between it and the dock.
TEST(Navigator, GetsRoundToTheFrontOfSomebodyWhoTurnsTheirBack) {
  WithOperator s("launch; go 1.0 0 0.1; hold 1; home");
  s.body_is_seen = true;
  s.look_every = 0.2;
  ASSERT_TRUE(s.run([&] { return s.nav.phase() == NavPhase::kGoing; }, 30));
  s.person.faces = 3.14159;  // while the drone is away
  ASSERT_TRUE(s.run([&] { return s.finished(); }, 90));
  EXPECT_TRUE(s.nav.docked()) << s.command.reason;
  EXPECT_LT(norm(s.state.position - s.person.at), 0.02);
  EXPECT_GT(s.person.closest_body, kHull + 0.1);
}

namespace {

// Docks until it is this near in front of the chest.
bool docks_until(WithOperator& s, double out_m) {
  return s.run([&] { return s.nav.phase() == NavPhase::kDocking && s.nav.docking().offset().x < out_m; }, 90);
}

}  // namespace

TEST(Navigator, MovesAwayFromTheChestWhenThePositionIsLost) {
  WithOperator s("launch; go 1.5 0 0; hold 1; home");
  ASSERT_TRUE(docks_until(s, 0.2));
  s.state.estimate_valid = s.state.flow_works = false;
  s.trust = Trust::kLost;
  const double before = norm_xy(s.state.position - s.person.at);
  s.run([] { return false; }, 0.5);
  EXPECT_TRUE(s.command.velocity_only);
  EXPECT_GT(norm_xy(s.state.position - s.person.at), before + 0.15);
  ASSERT_TRUE(s.run([&] { return s.nav.phase() == NavPhase::kLanding; }, 5.0));  // it does not fly on blindly for ever
  EXPECT_GT(norm_xy(s.state.position - s.person.at), before + 0.6);
  EXPECT_LT(norm_xy(s.state.position - s.person.at), before + 1.0);
}

TEST(Navigator, DoesNotBackOutIntoTheOperator) {
  WithOperator s("launch; hold 500");
  ASSERT_TRUE(s.run([&] { return s.nav.phase() == NavPhase::kIdle; }, 30));
  s.trust = Trust::kLost;  // the flow sensor still works
  double nearest = INFINITY;
  s.run([&] {
    if (s.nav.phase() == NavPhase::kBackingOut) nearest = std::min(nearest, norm_xy(s.state.position - s.person.at));
    return s.nav.phase() == NavPhase::kReturning;
  }, 20);
  ASSERT_TRUE(s.was_in(NavPhase::kBackingOut));
  EXPECT_GT(nearest, 0.7);
}

TEST(Navigator, LeavesTheChestBeforeTheBatteryMakesItLand) {
  for (const double charge : {0.23, 0.07}) {  // low, and empty
    WithOperator s("launch; go 1.5 0 0; hold 1; home");
    ASSERT_TRUE(docks_until(s, 0.3));
    s.charge = charge;
    ASSERT_TRUE(s.run([&] { return s.nav.phase() == NavPhase::kLanding; }, 10));
    EXPECT_GT(norm_xy(s.state.position - s.person.at), 0.9) << charge;
    EXPECT_FALSE(s.nav.docked());
  }
}

TEST(Navigator, RecalledWhileItLeavesTheDockItFirstGetsClearOfIt) {
  WithOperator s("launch; hold 500");
  ASSERT_TRUE(s.run([&] { return s.nav.phase() == NavPhase::kClimbing; }, 20));
  const Vec3 seat = s.state.position;
  s.run([] { return false; }, 0.5);
  ASSERT_TRUE(s.nav.go_home());
  EXPECT_EQ(s.nav.home_cause(), HomeCause::kAsked);  // the operator sees at once that it was understood
  ASSERT_TRUE(s.run([&] { return s.nav.phase() != NavPhase::kClimbing; }, 10));
  EXPECT_GT(norm_xy(s.state.position - seat), 0.6);
  EXPECT_FALSE(s.was_in(NavPhase::kIdle));
  EXPECT_TRUE(s.run([&] { return s.nav.docked(); }, 60));
}

TEST(Navigator, LeavesTheChestBeforeItLandsOnRequest) {
  WithOperator s("launch; go 1.5 0 0; hold 1; home");
  ASSERT_TRUE(docks_until(s, 0.3));
  EXPECT_TRUE(s.nav.land());
  ASSERT_TRUE(s.run([&] { return s.nav.phase() == NavPhase::kLanding; }, 10));
  EXPECT_GT(norm_xy(s.state.position - s.person.at), 0.9);
}

// Docking knows no map. It would push against the wall for a minute.
TEST(Navigator, DocksOnlyWhereThereIsRoomInFrontOfTheChest) {
  for (const double room : {1.25, 0.6}) {  // about 1.05 m is the least
    WithOperator s("launch; go 0.6 0 0.1; hold 6; home");
    s.look_every = 0.2;
    ASSERT_TRUE(s.run([&] { return s.nav.phase() == NavPhase::kIdle; }, 30));
    s.person.speed = 0.6;
    s.person.way = {{-2.5, 0.0, 1.35}, {-2.5, -3.0 + room, 1.35}};  // and they stop in front of the south wall, looking at it
    s.closest = INFINITY;
    const bool wide = room > 1.0;
    double seen_docking = 0.0;
    s.run([&] {
      seen_docking += s.nav.phase() == NavPhase::kDocking ? kDt : 0.0;
      return s.finished();
    }, 80);
    EXPECT_EQ(s.nav.docked(), wide) << room << " " << s.command.reason;
    EXPECT_EQ(seen_docking > 0.0, wide) << room;
    EXPECT_GT(s.closest, 0.1) << room;  // from any wall
  }
}

// They move on before it is done, twice. That is not the drone's fault, and at the third stop it still tries.
TEST(Navigator, DoesNotCountDockingsThatTheOperatorBrokeOff) {
  WithOperator s("launch; go 1.5 0 0; hold 1; home");
  s.boxes = {{{-20, -20, -0.2}, {20, 20, 0}}};
  s.person.speed = 0.6;
  for (int stop = 0; stop < 2; ++stop) {
    ASSERT_TRUE(docks_until(s, 0.6)) << stop << " " << s.command.reason;
    s.person.leg = 0;
    s.person.way = {s.person.at + Vec3{0.0, stop == 0 ? 9.0 : -9.0, 0.0}};  // longer than docking waits for them to stand again
    double most = 0.0;
    ASSERT_TRUE(s.run([&] {
      most = std::max(most, norm_xy(s.state.position - s.person.at));
      return !s.person.walking();
    }, 60));
    EXPECT_LT(most, 2.6);  // it does not lose them while it backs off
    EXPECT_FALSE(s.nav.docked());
  }
  ASSERT_TRUE(s.run([&] { return s.finished(); }, 60));
  EXPECT_TRUE(s.nav.docked()) << s.command.reason;
}

// The reserve was for the way to where they were.
TEST(Navigator, DoesNotFollowUntilTheMotorsStop) {
  WithOperator s("launch; go 6 0 0; hold 500; home");
  s.boxes = {{{-20, -20, -0.2}, {60, 20, 0}}};
  s.look_every = 0.5;
  s.charge = 0.42;
  s.watts = 60.0;  // so that the test is short
  s.person.speed = 1.0;
  s.person.starts_at = 12.0;
  s.person.way = {{-60.0, 1.5, 1.35}};
  ASSERT_TRUE(s.run([&] { return s.nav.phase() == NavPhase::kLanding; }, 200));
  EXPECT_EQ(s.nav.home_cause(), HomeCause::kBattery);
  EXPECT_GT(s.charge, 0.18);
}

// Arming was broken off because the operator walked on with the drone in the dock. Then it took off somewhere else.
TEST(Navigator, StartsAnewWhereItReallyTakesOff) {
  WithOperator s("launch; go 1.2 0 0; hold 500; home");
  ASSERT_TRUE(s.run([&] { return s.nav.phase() == NavPhase::kArming && s.nav.next_step() == 1U; }, 30));
  s.person.at = s.start = s.state.position = {2.5, -1.0, 1.35};
  s.person.steps = {s.person.at};
  s.person.stood_since = s.state.time_s;
  ASSERT_TRUE(s.run([&] { return s.nav.phase() == NavPhase::kWaitEstimate; }, 5));
  ASSERT_TRUE(s.run([&] { return s.nav.phase() == NavPhase::kIdle; }, 30));
  EXPECT_LT(norm_xy(s.nav.home() - s.person.at), 0.01);
  EXPECT_LT(s.nav.way_home_m(), 2.0);
  EXPECT_EQ(s.nav.next_step(), 1U);
  s.station = false;  // and without a radio it comes back to this place
  s.person.radio_until = 0.0;
  ASSERT_TRUE(s.run([&] { return s.finished(); }, 120));
  EXPECT_LT(norm_xy(s.state.position - s.person.at), 1.5);
}

// Without vision a drone that snaps round finds nothing again. It did so at 4.4 rad/s.
TEST(Navigator, TurnsSlowlyWhileVisionIsLost) {
  Simulation s("launch; go 4.5 -3 0.4; hold 1; home");
  ASSERT_TRUE(s.until([&] { return s.state.position.x > 0.5; }, 60));
  s.trust = Trust::kLost;
  double last = s.command.reference.yaw, fastest = 0.0, turned = 0.0;
  s.until([&] {
    if (s.nav.phase() == NavPhase::kHolding && s.was_in(NavPhase::kHolding)) {
      const double step = std::abs(wrap_angle(s.command.reference.yaw - last));
      fastest = std::max(fastest, step / kDt);
      turned += step;
    }
    last = s.command.reference.yaw;
    return s.nav.phase() == NavPhase::kBackingOut;
  }, 10);
  EXPECT_LT(fastest, 1.25);
  EXPECT_GT(turned, 0.3);  // it still turns to where there is something to see
}

// In a corridor there is no straight way past them, and the way back along the trail leads nowhere either. It has to plan one.
TEST(Navigator, PlansItsWayPastSomebodyInACorridor) {
  WithOperator s("launch; go 1.5 0 0.1; hold 1; home");
  s.boxes = {{{-20, -20, -0.2}, {20, 20, 0}}, {{-20, 2.2, 0}, {20, 2.4, 2.6}}, {{-20, 0.6, 0}, {20, 0.8, 2.6}}};
  s.body_is_seen = true;
  s.look_every = 0.2;
  s.lag_s = 0.25;
  ASSERT_TRUE(s.run([&] { return s.nav.phase() == NavPhase::kGoing; }, 30));
  s.person.speed = 0.6;
  s.person.way = {{-4.5, 1.5, 1.35}};  // away from the drone, and they do not turn round
  ASSERT_TRUE(s.run([&] { return s.finished(); }, 100)) << s.command.reason;
  EXPECT_TRUE(s.nav.docked()) << s.command.reason;
  EXPECT_GT(s.person.closest_body, kHull + 0.1);
  EXPECT_GT(s.closest, kHull);
}
