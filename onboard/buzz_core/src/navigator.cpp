#include "buzz/navigator.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>

namespace buzz {

std::string_view to_string(NavPhase phase) {
  switch (phase) {
    case NavPhase::kWaitEstimate: return "wait_estimate";
    case NavPhase::kArming: return "arming";
    case NavPhase::kClimbing: return "climbing";
    case NavPhase::kIdle: return "idle";
    case NavPhase::kGoing: return "going";
    case NavPhase::kReturning: return "returning";
    case NavPhase::kHolding: return "holding";
    case NavPhase::kBackingOut: return "backing_out";
    case NavPhase::kLanding: return "landing";
    case NavPhase::kDone: return "done";
    case NavPhase::kAborted: return "aborted";
  }
  return "unknown";
}

std::string_view to_string(GoalResult result) {
  switch (result) {
    case GoalResult::kNone: return "none";
    case GoalResult::kActive: return "active";
    case GoalResult::kReached: return "reached";
    case GoalResult::kUnreachable: return "unreachable";
    case GoalResult::kInterrupted: return "interrupted";
  }
  return "unknown";
}

Navigator::Navigator(NavConfig config, MapConfig map, PlannerConfig planner)
    : config_(config), map_(map), planner_(planner), follower_(config.follow) {}

void Navigator::enter(NavPhase phase) {
  phase_ = phase;
  phase_start_ = now_;
}

bool Navigator::in_flight() const {
  switch (phase_) {
    case NavPhase::kClimbing:
    case NavPhase::kIdle:
    case NavPhase::kGoing:
    case NavPhase::kReturning:
    case NavPhase::kHolding:
    case NavPhase::kBackingOut: return true;
    default: return false;
  }
}

void Navigator::land_because(std::string_view reason) {
  aborted_ = true;
  reason_ = reason;
  if (goal_result_ == GoalResult::kActive) goal_result_ = GoalResult::kInterrupted;
  enter(NavPhase::kLanding);
}

bool Navigator::launch() {
  if (phase_ != NavPhase::kWaitEstimate) return false;
  launch_requested_ = true;
  return true;
}

bool Navigator::go_to(const Vec3& goal) {
  if (homing_ || !is_finite(goal) || (phase_ != NavPhase::kIdle && phase_ != NavPhase::kGoing)) return false;
  goal_ = home_ + rotate(from_yaw(home_yaw_), goal);
  goal_result_ = GoalResult::kActive;
  losses_ = 0;
  resume_goal();
  bumps_ = 0;
  return true;
}

void Navigator::resume_goal() {
  on_trail_ = false;
  plan_anew();
  last_way_ = now_;
  arrived_since_ = stuck_since_ = near_.since = around_.since = -1.0;
  ignore_map_ = false;
  enter(NavPhase::kGoing);
}

bool Navigator::go_home() {
  if (!in_flight()) return false;
  homing_ = true;
  if (goal_result_ == GoalResult::kActive) goal_result_ = GoalResult::kInterrupted;
  if (phase_ == NavPhase::kHolding || phase_ == NavPhase::kBackingOut) return true;  // it goes home after that
  go_home_now();
  return true;
}

void Navigator::go_home_now() {
  goal_ = home_ + Vec3{0.0, 0.0, config_.height_m};
  on_trail_ = false;
  plan_anew();
  last_way_ = now_;
  arrived_since_ = stuck_since_ = near_.since = around_.since = -1.0;
  ignore_map_ = false;
  bumps_ = 0;
  enter(NavPhase::kReturning);
}

bool Navigator::land() {
  if (!in_flight()) return false;
  if (goal_result_ == GoalResult::kActive) goal_result_ = GoalResult::kInterrupted;
  enter(NavPhase::kLanding);
  return true;
}

void Navigator::see(const Vec3& origin, const std::vector<VoxelMap::Ray>& rays, bool dusty) {
  map_.insert(origin, rays, dusty);
  if (!in_flight()) return;
  for (const Pane& pane : glass_.update(origin, rays)) {
    map_.add_glass(pane.foot, pane.normal, config_.pane_radius_m, trail_.way_home());
    ++panes_;
    last_plan_ = -1e9;  // search again, but let a search that is under way finish first: long ones would never end
  }
}

void Navigator::update_lamp(Trust trust) {
  if (phase_ == NavPhase::kDone || phase_ == NavPhase::kAborted) {
    lamp_ = 0.0;
  } else if (trust != Trust::kGood) {
    lamp_ = 1.0;
  } else if (brightness_ < 55.0) {
    lamp_ = std::min(1.0, lamp_ + 0.02);
  } else if (brightness_ > 85.0) {
    lamp_ = std::max(0.0, lamp_ - 0.005);  // slowly, and only while the picture is as bright as the camera can make it
  }
}

// Vision comes back sooner in front of a wall than in front of an empty, dusty room. Counts the directions in the
// camera's view that end at something between 0.4 and 3 m away, for 16 headings.
double Navigator::yaw_with_most_to_see() const {
  constexpr double kPi = 3.14159265358979, kNearM = 0.4, kFarM = 3.0;
  constexpr int kHeadings = 16, kHalfView = 2;  // the camera sees about 90 degrees
  std::array<int, kHeadings> seen{};
  for (int i = 0; i < kHeadings; ++i) {
    const double yaw = state_.yaw + 2.0 * kPi * i / kHeadings;
    for (const double slope : {-0.4, -0.2, 0.0, 0.2, 0.4}) {
      double d = 0.1;
      while (d < kFarM && !map_.occupied(map_.cell(state_.position + Vec3{d * std::cos(yaw), d * std::sin(yaw), d * slope}))) d += 0.1;
      if (d >= kNearM && d < kFarM) ++seen[static_cast<std::size_t>(i)];
    }
  }
  int best = 0, most = -1;
  for (int turn = 0; turn <= kHeadings / 2; ++turn) {  // smallest turn first, so it wins if two are equally good
    for (const int heading : {turn, (kHeadings - turn) % kHeadings}) {
      int sum = 0;
      for (int k = -kHalfView; k <= kHalfView; ++k) sum += seen[static_cast<std::size_t>((heading + k + kHeadings) % kHeadings)];
      if (sum > most) {
        most = sum;
        best = heading;
      }
    }
  }
  return wrap_angle(state_.yaw + 2.0 * kPi * best / kHeadings);
}

void Navigator::hold_here() {
  // The goal stays open for a moment: vision often comes back once the lamp is on.
  if (goal_result_ == GoalResult::kActive && ++losses_ > config_.max_losses) goal_result_ = GoalResult::kInterrupted;
  if (!climbed_ && ++losses_ > config_.max_losses) {
    land_because("vision kept failing during the climb");
    return;
  }
  follower_.hold(usable() ? state_.position : follower_.reference().position, usable() ? yaw_with_most_to_see() : state_.yaw);
  enter(NavPhase::kHolding);
}

void Navigator::back_out() {
  if (goal_result_ == GoalResult::kActive) goal_result_ = GoalResult::kInterrupted;
  auto path = trail_.way_to_trusted(config_.back_out_margin_m);
  path.insert(path.begin(), follower_.reference().position);
  // Never back down to the floor: the trail starts there.
  while (path.size() > 1 && path.back().z < home_.z + 0.5) path.pop_back();
  follower_.start(std::move(path), follower_.reference().yaw);
  waiting_since_ = near_.since = -1.0;
  backed_out_ = true;
  enter(NavPhase::kBackingOut);
}

// Without vision and flow, the autopilot only adds up accelerations. It still calls that a position for 5 s, but by
// then it is metres off.
void Navigator::watch_for_blindness(Trust trust) {
  const bool guessing = trust == Trust::kLost && !state_.flow_works;
  if (!guessing) guessing_since_ = -1.0;
  else if (guessing_since_ < 0.0) guessing_since_ = now_;
  const bool guessed_too_long = guessing && now_ - guessing_since_ > config_.flow_gap_s;
  if (usable() && !guessed_too_long) blind_since_ = -1.0;
  else if (blind_since_ < 0.0) blind_since_ = guessed_too_long ? guessing_since_ : now_;
}

void Navigator::react_to_trust(Trust trust) {
  if (trust != Trust::kLost) backed_out_ = false;
  if (!in_flight()) return;
  if (!state_.armed) {
    land_because("disarmed in flight");
    return;
  }
  watch_for_blindness(trust);
  if (blind_since_ >= 0.0) {
    if (phase_ != NavPhase::kHolding) hold_here();
    if (now_ - blind_since_ > config_.blind_hold_s) land_because("no position left to hold on");
    return;
  }
  // On the way home, or already backing out, the drone keeps going on flow and range.
  if (homing_ || phase_ == NavPhase::kHolding || phase_ == NavPhase::kBackingOut) return;
  if (trust == Trust::kLost) hold_here();
}

void Navigator::step_hold(Trust trust) {
  if (blind_since_ >= 0.0) return;
  if (trust == Trust::kLost && (homing_ || backed_out_)) {
    // Stopped again although vision never came back. Waiting has not helped, so go home on flow.
    if (!homing_) reason_ = "vision did not come back, going home without it";
    homing_ = true;
    go_home_now();
  } else if (trust == Trust::kLost) {
    if (in_phase() > config_.lost_hold_s) back_out();
  } else if (homing_) {
    go_home_now();
  } else if (!climbed_) {
    resume_climb();
  } else if (goal_result_ == GoalResult::kActive) {
    resume_goal();
  } else {
    enter(NavPhase::kIdle);  // it was only hovering, so it keeps hovering
  }
}

void Navigator::step_ground(Trust trust) {
  const bool ready = trust != Trust::kLost && usable();
  if (!ready) {
    trusted_since_ = -1.0;
    if (phase_ == NavPhase::kArming) enter(NavPhase::kWaitEstimate);
    return;
  }
  // A drone standing on the ground does not move. If its position does, it must not fly by it.
  constexpr double kYawWander = 0.1;
  const bool wanders = norm(state_.position - resting_at_) > config_.ground_wander_m || std::abs(wrap_angle(state_.yaw - resting_yaw_)) > kYawWander;
  if (trusted_since_ < 0.0 || wanders) {
    trusted_since_ = now_;
    resting_at_ = state_.position;
    resting_yaw_ = state_.yaw;
    if (phase_ == NavPhase::kArming) enter(NavPhase::kWaitEstimate);
    return;
  }
  if (phase_ == NavPhase::kWaitEstimate) {
    if (!launch_requested_ || now_ - trusted_since_ < config_.settle_s) return;
    home_ = state_.position;
    home_yaw_ = state_.yaw;
    follower_.hold(home_, home_yaw_);
    map_.restart_at(home_);
    trail_.add(home_);
    enter(NavPhase::kArming);
  } else if (state_.armed && state_.offboard) {
    enter(NavPhase::kClimbing);
  } else if (in_phase() > config_.arming_timeout_s) {
    aborted_ = true;
    reason_ = "arming refused";
    enter(NavPhase::kAborted);
  }
}

void Navigator::resume_climb() {
  climb_height_ = std::max(0.0, state_.position.z - home_.z);
  enter(NavPhase::kClimbing);
}

void Navigator::step_climb(double dt) {
  climb_height_ = std::min(config_.height_m, climb_height_ + config_.climb_speed * dt);
  const Vec3 top = home_ + Vec3{0.0, 0.0, config_.height_m};
  follower_.hold(home_ + Vec3{0.0, 0.0, climb_height_}, home_yaw_);
  if (norm_xy(state_.position - top) > config_.takeoff_wander_m) {
    land_because("the position ran away during takeoff");
  } else if (norm(state_.position - top) < 0.08) {
    climbed_ = true;
    enter(NavPhase::kIdle);
  } else if (in_phase() > config_.climb_timeout_s) {
    land_because("climb timed out");
  }
}

void Navigator::plan_anew() {
  planning_ = way_found_ = false;
  last_plan_ = -1e9;
}

void Navigator::start_planning() {
  last_plan_ = now_;
  planning_ = true;
  planner_.set_unknown_cost(homing_ ? config_.unknown_cost_home : config_.unknown_cost);
  planner_.begin(map_, follower_.reference().position, goal_);
}

// Two ways of about the same length would otherwise take turns, and the drone would turn around between them for ever.
bool Navigator::rather_keeps_old_path(const std::vector<Vec3>& path) const {
  const auto old = follower_.remaining_path();
  if (old.size() < 2 || norm(old.back() - path.back()) > 0.3) return false;
  const double cost = planner_.cost_of(map_, old);
  return std::isfinite(cost) && planner_.cost_of(map_, path) > config_.worth_changing * cost;
}

// A long search takes several steps. Until it is done the drone keeps following its old path.
void Navigator::continue_planning() {
  std::vector<Vec3> path;
  const auto started = std::chrono::steady_clock::now();  // only measured, never used for decisions
  const auto result = planner_.advance(map_, config_.search_per_step, path);
  planning_ms_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
  if (!result) return;
  planning_ = false;
  const bool had_way = way_found_;
  ++searches_;
  last_search_ = *result;
  way_found_ = *result == PlanResult::kFound;
  if (!way_found_) return;
  last_way_ = now_;
  if (had_way && rather_keeps_old_path(path)) return;
  // The reference has moved on since the search began.
  const Vec3 here = follower_.reference().position;
  if (path.size() > 1 && map_.clear_line(here, path[1])) path.front() = here;
  else path.insert(path.begin(), here);
  follower_.start(std::move(path), follower_.reference().yaw);
}

void Navigator::use_trail_home() {
  on_trail_ = true;
  planning_ = false;
  trail_.rewind_to(state_.position);
  auto path = trail_.way_home();
  path.insert(path.begin(), follower_.reference().position);
  // The trail starts on the floor. Stop above it.
  while (path.size() > 1 && norm(path.back() - home_) < config_.height_m * 0.9) path.pop_back();
  path.push_back(home_ + Vec3{0.0, 0.0, config_.height_m});
  follower_.start(std::move(path), follower_.reference().yaw);
}

bool Navigator::noticed_invisible_obstacle() {
  const Vec3 push = follower_.reference().position - state_.position;
  const bool pushing = norm(push) > config_.follow.max_lag_m && norm(state_.velocity) < 0.1;
  if (!pushing) {
    stuck_since_ = -1.0;
    return false;
  }
  if (stuck_since_ < 0.0) stuck_since_ = now_;
  if (now_ - stuck_since_ < config_.stuck_s) return false;
  stuck_since_ = -1.0;
  ++bumps_;
  ++all_bumps_;
  // Far enough ahead that the drone itself is not inside the blocked zone.
  const double f = 1.0 / norm(push);
  const Vec3 way{push.x * f, push.y * f, push.z * f};
  map_.add_glass(state_.position + Vec3{way.x * 0.35, way.y * 0.35, way.z * 0.35}, way, 0.35, trail_.way_home());
  follower_.hold(state_.position, state_.yaw);
  last_plan_ = -1e9;
  return true;
}

double Navigator::stayed_near(Anchor& anchor, double distance_m) {
  if (anchor.since < 0.0 || norm(state_.position - anchor.from) > distance_m) anchor = {state_.position, now_};
  return now_ - anchor.since;
}

bool Navigator::no_progress() {
  const bool still = stayed_near(near_, 0.3) > config_.no_progress_s;
  const bool started = around_.since >= 0.0;
  const double around = stayed_near(around_, 1.0);
  if (started && around == 0.0) ignore_map_ = false;  // out of the difficult spot
  return still || around > config_.dithering_s;
}

// Whatever keeps the drone in place, it must not wait there until the battery is empty.
void Navigator::give_up_on_path() {
  near_.since = around_.since = -1.0;
  if (!homing_) {
    goal_result_ = GoalResult::kUnreachable;
    follower_.hold(state_.position, state_.yaw);
    enter(NavPhase::kIdle);
  } else if (!on_trail_) {
    use_trail_home();
  } else {
    ignore_map_ = true;  // it came this way, so the trail is free even if the map says otherwise
  }
}

void Navigator::step_travel(double dt, Trust trust) {
  if (noticed_invisible_obstacle() && bumps_ >= config_.max_bumps && !homing_) {
    goal_result_ = GoalResult::kUnreachable;
    enter(NavPhase::kIdle);
    return;
  }
  if (no_progress()) {
    give_up_on_path();
    if (phase_ != NavPhase::kGoing && phase_ != NavPhase::kReturning) return;
  }
  const bool blocked = follower_.blocked_within(map_, 1.5);
  const bool due = !on_trail_ && !follower_.arrived() && now_ - last_plan_ >= (blocked ? 0.3 : config_.replan_s);
  if (!planning_ && !on_trail_ && (due || last_plan_ < 0.0)) start_planning();
  if (planning_) continue_planning();
  // A drone on its way home never gives up: without a planned path it follows its own trail.
  if (!on_trail_ && !planning_ && now_ - last_way_ > config_.give_up_s) {
    if (homing_) {
      use_trail_home();
    } else {
      goal_result_ = GoalResult::kUnreachable;
      follower_.hold(follower_.reference().position, follower_.reference().yaw);
      enter(NavPhase::kIdle);
      return;
    }
  }
  const double speed = trust == Trust::kGood && !ignore_map_ ? config_.cruise_speed : config_.shaky_speed;
  follower_.update(dt, state_.position, state_.yaw, speed, ignore_map_ ? nullptr : &map_, !ignore_map_);
  // The goal may have been moved to the nearest free spot, so arriving means the end of the path.
  const bool there = follower_.arrived() && way_found_ && !planning_ && norm(state_.position - follower_.reference().position) < config_.arrive_m;
  const bool trail_done = on_trail_ && follower_.arrived();
  if (!there && !trail_done) {
    arrived_since_ = -1.0;
    return;
  }
  if (arrived_since_ < 0.0) arrived_since_ = now_;
  if (now_ - arrived_since_ < config_.arrive_hold_s) return;
  if (homing_) {
    enter(NavPhase::kLanding);
  } else {
    goal_result_ = GoalResult::kReached;
    enter(NavPhase::kIdle);
  }
}

void Navigator::step_back_out(double dt, Trust trust) {
  follower_.update(dt, state_.position, state_.yaw, config_.shaky_speed, &map_, false);
  const bool stuck = stayed_near(near_, 0.2) > config_.back_out_stuck_s;
  if (!follower_.arrived() && !stuck && waiting_since_ < 0.0) return;
  if (waiting_since_ < 0.0) {
    waiting_since_ = now_;
    if (!follower_.arrived()) follower_.hold(state_.position, state_.yaw);
  }
  const bool recovered = trust != Trust::kLost;
  if (!recovered && now_ - waiting_since_ < config_.recover_wait_s) return;
  trail_.rewind_to(state_.position);
  if (recovered && !homing_ && !climbed_) {
    resume_climb();
    return;
  }
  enter(NavPhase::kIdle);
  if (!recovered && !homing_) reason_ = "vision did not come back, going home without it";
  if (!recovered || homing_) go_home();
}

NavCommand Navigator::update(const VehicleState& state, Trust trust) {
  const double dt = std::clamp(state.time_s - now_, 0.0, 0.1);
  now_ = state.time_s;
  state_ = state;
  update_lamp(trust);
  react_to_trust(trust);
  if (in_flight() && phase_ != NavPhase::kHolding && phase_ != NavPhase::kBackingOut) {
    trail_.add(state_.position, trust != Trust::kLost);
  }
  switch (phase_) {
    case NavPhase::kWaitEstimate:
    case NavPhase::kArming: step_ground(trust); break;
    case NavPhase::kClimbing: step_climb(dt); break;
    case NavPhase::kGoing:
    case NavPhase::kReturning: step_travel(dt, trust); break;
    case NavPhase::kHolding: step_hold(trust); break;
    case NavPhase::kBackingOut: step_back_out(dt, trust); break;
    case NavPhase::kLanding:
      if (state_.landed && !state_.armed) {
        enter(aborted_ ? NavPhase::kAborted : NavPhase::kDone);
      } else if (in_phase() > config_.landing_timeout_s) {
        aborted_ = true;
        if (reason_.empty()) reason_ = "landing timed out";
        enter(NavPhase::kAborted);
      }
      break;
    case NavPhase::kIdle:
    case NavPhase::kDone:
    case NavPhase::kAborted: break;
  }
  return command();
}

NavCommand Navigator::command() const {
  NavCommand out;
  out.phase = phase_;
  out.reason = reason_;
  out.lamp = lamp_;
  out.reference = follower_.reference();
  out.stream_setpoint = in_flight() || phase_ == NavPhase::kArming;
  out.velocity_only = in_flight() && !usable();
  // PX4 needs a steady setpoint stream before it accepts offboard mode.
  const bool warm = phase_ == NavPhase::kArming && in_phase() > 1.0;
  out.request_offboard = (warm || in_flight()) && !state_.offboard;
  out.request_arm = warm && state_.offboard && !state_.armed;
  out.request_land = phase_ == NavPhase::kLanding;
  return out;
}

}  // namespace buzz
