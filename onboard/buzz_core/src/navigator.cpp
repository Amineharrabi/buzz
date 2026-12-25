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

std::string_view to_string(HomeCause cause) {
  switch (cause) {
    case HomeCause::kNone: return "none";
    case HomeCause::kAsked: return "asked";
    case HomeCause::kLinkLost: return "link_lost";
    case HomeCause::kVision: return "vision";
    case HomeCause::kBattery: return "battery";
  }
  return "unknown";
}

Navigator::Navigator(NavConfig config, MapConfig map, PlannerConfig planner)
    : config_(config), map_(map), planner_(planner), follower_(config.follow), energy_(config.energy) {}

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
  landing_blind_ = false;
  enter(NavPhase::kLanding);
}

bool Navigator::launch() {
  if (phase_ != NavPhase::kWaitEstimate) return false;
  launch_requested_ = true;
  return true;
}

bool Navigator::go_to(const Vec3& goal) { return set_goal(home_ + rotate(from_yaw(home_yaw_), goal), {}); }

bool Navigator::fly_to(const Vec3& place, std::optional<double> yaw) {
  return set_goal(fix().to_map(place), yaw ? std::optional(wrap_angle(*yaw + fix().yaw)) : std::nullopt);
}

bool Navigator::set_goal(const Vec3& place, std::optional<double> yaw) {
  if (homing_ || !is_finite(place) || (phase_ != NavPhase::kIdle && phase_ != NavPhase::kGoing)) return false;
  goal_ = place;
  goal_yaw_ = yaw && std::isfinite(*yaw) ? yaw : std::nullopt;
  goal_result_ = GoalResult::kActive;
  losses_ = 0;
  resume_goal();
  bumps_ = dead_ends_ = 0;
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
  if (home_cause_ == HomeCause::kLinkLost) home_cause_ = HomeCause::kNone;  // or a station that carries on after a lost link would undo the recall
  head_home(HomeCause::kAsked, "");
  return true;
}

void Navigator::head_home(HomeCause cause, std::string_view why) {
  if (cause > home_cause_) {
    home_cause_ = cause;
    reason_ = why;
  }
  if (homing_) return;
  homing_ = true;
  map_.allow_squeezing(true);
  if (goal_result_ == GoalResult::kActive) goal_result_ = GoalResult::kInterrupted;
  if (phase_ != NavPhase::kHolding && phase_ != NavPhase::kBackingOut) go_home_now();  // otherwise it goes home after that
}

bool Navigator::resume() {
  if (phase_ != NavPhase::kReturning || home_cause_ > HomeCause::kLinkLost) return false;
  homing_ = false;
  home_cause_ = HomeCause::kNone;
  reason_ = {};
  map_.allow_squeezing(false);
  follower_.hold(follower_.reference().position, follower_.reference().yaw);
  enter(NavPhase::kIdle);
  return true;
}

double Navigator::way_home_m() const {
  if (phase_ == NavPhase::kReturning && (on_trail_ || way_found_)) return follower_.remaining_m();
  const double way = web_.way_home_m();
  return std::isfinite(way) ? way : trail_.length();
}

void Navigator::watch_battery() {
  if (energy_.empty(now_)) land_because("battery empty");
  else if (energy_.must_land(now_) && blocked_ways_ > 0) land_because("no way home before the battery ran low");
  else if (home_cause_ != HomeCause::kBattery && energy_.must_go_home(now_, way_home_m())) head_home(HomeCause::kBattery, "just enough battery left to get home");
}

void Navigator::watch_link() {
  if (heard_s_ >= 0.0 && !homing_ && now_ - heard_s_ > config_.link_patience_s) head_home(HomeCause::kLinkLost, "radio link lost");
}

void Navigator::go_home_now() {
  goal_ = home_ + Vec3{0.0, 0.0, config_.height_m};
  plan_anew();
  last_way_ = now_;
  arrived_since_ = stuck_since_ = near_.since = around_.since = -1.0;
  ignore_map_ = false;
  bumps_ = 0;
  retrace();
  enter(NavPhase::kReturning);
}

bool Navigator::land() {
  if (!in_flight()) return false;
  if (goal_result_ == GoalResult::kActive) goal_result_ = GoalResult::kInterrupted;
  enter(NavPhase::kLanding);
  return true;
}

void Navigator::see(const Vec3& origin, const std::vector<VoxelMap::Ray>& rays, bool dusty) {
  if (!in_flight() && phase_ != NavPhase::kLanding) {
    map_.insert(origin, rays, dusty);
    return;
  }
  matcher_.match(map_, origin, rays, trust_);
  // A landing needs no map. A copy of the room drawn in the wrong place would fit the next picture, and make the drone sure of it.
  if (phase_ == NavPhase::kLanding && matcher_.astray()) return;
  const Vec3 eye = fix().to_map(origin);
  std::vector<VoxelMap::Ray> placed = rays;
  for (auto& ray : placed) ray.end = fix().to_map(ray.end);
  map_.insert(eye, placed, dusty);
  for (const Pane& pane : glass_.update(eye, placed)) {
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
  const bool guessing = !measures_movement(trust);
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
    if (now_ - blind_since_ <= config_.blind_hold_s) return;
    const double since = blind_since_;
    land_because("no position left to hold on");
    landing_blind_ = true;
    lost_at_ = since;
    found_since_ = -1.0;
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
    head_home(HomeCause::kVision, "vision did not come back, going home without it");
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
    matcher_.restart();
    trail_.add(home_);
    web_.add(home_, map_);
    energy_.take_off(now_);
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
  planner_.set_unknown_cost(homing_ && blocked_ways_ == 0 ? config_.unknown_cost_home : config_.unknown_cost);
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

// Home through places it has flown through. That needs no long search, and the battery rule counts on just this way.
void Navigator::retrace() {
  auto way = web_.way_home();
  if (way.empty()) {
    web_.reopen();
    way = web_.way_home();
  }
  on_trail_ = true;
  planning_ = false;
  way_blocked_since_ = -1.0;
  way.front() = follower_.reference().position;
  // The first place is on the floor. Stop above it.
  while (way.size() > 1 && norm(way.back() - home_) < config_.height_m * 0.9) way.pop_back();
  way.push_back(home_ + Vec3{0.0, 0.0, config_.height_m});
  follower_.start(planner_.straighten(map_, way), follower_.reference().yaw);
}

// The first place on the way ahead that the map calls blocked.
std::optional<Vec3> Navigator::next_obstacle(double within_m) const {
  const auto way = follower_.remaining_path();
  double along = 0.0;
  for (std::size_t i = 1; i < way.size() && along < within_m; ++i) {
    const Vec3 leg = way[i] - way[i - 1];
    const int steps = std::max(1, static_cast<int>(std::ceil(norm(leg) / map_.voxel())));
    for (int k = 1; k <= steps; ++k) {
      const double t = static_cast<double>(k) / steps;
      const Vec3 p = way[i - 1] + Vec3{t * leg.x, t * leg.y, t * leg.z};
      if (along + t * norm(leg) > within_m) break;
      if (map_.blocked(map_.cell(p))) return p;
    }
    along += norm(leg);
  }
  return std::nullopt;
}

// While retracing: the position has drifted since the drone came this way, and rubble may have come down.
void Navigator::keep_way_clear() {
  if (ignore_map_) return;
  const auto obstacle = next_obstacle(1.0);
  if (!obstacle) {
    way_blocked_since_ = -1.0;
    return;
  }
  if (way_blocked_since_ < 0.0) way_blocked_since_ = now_;
  if (now_ - last_mend_ >= 0.5) {
    last_mend_ = now_;
    if (mend_way()) {
      way_blocked_since_ = -1.0;
      return;
    }
  }
  if (now_ - way_blocked_since_ > config_.mend_s) leave_way(*obstacle);
}

// Around whatever is in the way, and back to the old way behind it.
bool Navigator::mend_way() {
  const auto way = follower_.remaining_path();
  constexpr double kFurthest = 5.0, kApart = 0.4;
  double along = 0.0, tried = 0.0;
  bool met = false;
  int tries = 0;
  for (std::size_t i = 1; i < way.size() && along < kFurthest && tries < 5; ++i) {
    const Vec3 leg = way[i] - way[i - 1];
    const double length = norm(leg);
    for (double d = 0.1; d <= length && along + d < kFurthest && tries < 5; d += 0.1) {
      const Vec3 p = way[i - 1] + Vec3{d / length * leg.x, d / length * leg.y, d / length * leg.z};
      const bool blocked = map_.blocked(map_.cell(p));
      met = met || blocked;
      if (!met || blocked || along + d - tried < kApart) continue;
      tried = along + d;
      ++tries;
      planner_.set_unknown_cost(config_.unknown_cost_home);
      planner_.begin(map_, follower_.reference().position, p);
      std::vector<Vec3> around;
      if (planner_.advance(map_, config_.mend_cells, around) != PlanResult::kFound) continue;
      around.insert(around.end(), way.begin() + static_cast<std::ptrdiff_t>(i), way.end());
      around.insert(around.begin(), follower_.reference().position);
      follower_.start(std::move(around), follower_.reference().yaw);
      return true;
    }
    along += length;
  }
  return false;
}

// Not this way. First choice is another way it has flown, second choice whatever the map shows.
void Navigator::leave_way(const Vec3& obstacle) {
  constexpr double kRadiusM = 0.5;
  ++blocked_ways_;
  ignore_map_ = false;
  way_blocked_since_ = near_.since = around_.since = -1.0;
  follower_.hold(follower_.reference().position, follower_.reference().yaw);
  if (web_.close(obstacle, kRadiusM)) {
    retrace();
    return;
  }
  on_trail_ = false;
  last_way_ = now_;
  plan_anew();
}

// Something the camera does not show is in the way, in this direction of length 1.
void Navigator::block_ahead(const Vec3& way, double distance_m, double radius_m) {
  const auto flown = on_trail_ ? std::vector<Vec3>{} : trail_.way_home();  // on the trail, it is the trail that is blocked
  map_.add_glass(state_.position + Vec3{way.x * distance_m, way.y * distance_m, way.z * distance_m}, way, radius_m, flown);
}

// It has a path and does not get along on it, mostly in front of the edge of a pane it has not recognised as a whole.
bool Navigator::try_another_way() {
  constexpr double kAheadM = 0.5;
  const auto way = follower_.remaining_path();
  if (dead_ends_ >= config_.max_dead_ends || !way_found_ || way.size() < 2) return false;
  Vec3 ahead{};
  for (std::size_t i = 1; i < way.size() && norm(ahead) < kAheadM; ++i) ahead = way[i] - state_.position;
  const double length = norm(ahead);
  if (length < 0.1) return false;
  ++dead_ends_;
  block_ahead({ahead.x / length, ahead.y / length, ahead.z / length}, kAheadM, config_.pane_radius_m);
  follower_.hold(state_.position, state_.yaw);
  plan_anew();
  last_way_ = now_;
  return true;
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
  block_ahead({push.x * f, push.y * f, push.z * f}, 0.35, 0.35);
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
  if (!homing_ && try_another_way()) return;
  if (!homing_) {
    goal_result_ = GoalResult::kUnreachable;
    follower_.hold(state_.position, state_.yaw);
    enter(NavPhase::kIdle);
  } else if (!on_trail_) {
    web_.reopen();
    retrace();
  } else if (trail_is_blocked()) {
    leave_way(next_obstacle(1.5).value_or(state_.position));
  } else {
    ignore_map_ = true;  // it came this way, so it is free even if the map says otherwise
  }
}

// Something that was not there on the way in: a door fell shut, or rubble came down. Dust also leaves voxels behind, but few.
bool Navigator::trail_is_blocked() const {
  constexpr double kAheadM = 1.0;
  constexpr int kReach = 2;
  const auto way = follower_.remaining_path();
  std::vector<Cell> solid;
  double along = 0.0;
  for (std::size_t i = 1; i < way.size() && along < kAheadM; ++i) {
    const Vec3 leg = way[i] - way[i - 1];
    const double length = norm(leg);
    for (double d = 0.1; d <= length && along + d < kAheadM; d += 0.1) {
      const Cell c = map_.cell(way[i - 1] + Vec3{d / length * leg.x, d / length * leg.y, d / length * leg.z});
      for (int x = -kReach; x <= kReach; ++x) {
        for (int y = -kReach; y <= kReach; ++y) {
          for (int z = -kReach; z <= kReach; ++z) {
            const Cell near{c.x + x, c.y + y, c.z + z};
            if (map_.inside(near) && map_.occupied(near) && std::find(solid.begin(), solid.end(), near) == solid.end()) solid.push_back(near);
          }
        }
      }
    }
    along += length;
  }
  return static_cast<int>(solid.size()) >= config_.solid_voxels;
}

// Turn to where the goal asked to look. Returns true once that is done, or if it did not ask.
bool Navigator::face_goal(double dt) {
  if (!goal_yaw_ || homing_ || std::abs(wrap_angle(*goal_yaw_ - state_.yaw)) < config_.facing_rad) return true;
  const double most = config_.follow.turn_rate * dt;
  const double yaw = follower_.reference().yaw;
  follower_.hold(follower_.reference().position, wrap_angle(yaw + std::clamp(wrap_angle(*goal_yaw_ - yaw), -most, most)));
  return false;
}

void Navigator::step_travel(double dt, Trust trust) {
  if (noticed_invisible_obstacle()) {
    if (!homing_ && bumps_ >= config_.max_bumps) {
      goal_result_ = GoalResult::kUnreachable;
      enter(NavPhase::kIdle);
      return;
    }
    if (on_trail_ && !mend_way()) leave_way(next_obstacle(1.5).value_or(state_.position));
  }
  if (no_progress()) {
    give_up_on_path();
    if (phase_ != NavPhase::kGoing && phase_ != NavPhase::kReturning) return;
  }
  const bool blocked = follower_.blocked_within(map_, 1.5);
  const bool due = !on_trail_ && !follower_.arrived() && now_ - last_plan_ >= (blocked ? 0.3 : config_.replan_s);
  if (!planning_ && !on_trail_ && (due || last_plan_ < 0.0)) start_planning();
  if (planning_) continue_planning();
  if (on_trail_) keep_way_clear();
  // A drone on its way home never gives up: without a planned path it tries the way it came again.
  if (!on_trail_ && !planning_ && now_ - last_way_ > config_.give_up_s) {
    if (homing_) {
      web_.reopen();
      retrace();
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
  if ((!there && !trail_done) || !face_goal(dt)) {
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
  if (homing_) go_home_now();
  else if (!recovered) head_home(HomeCause::kVision, "vision did not come back, going home without it");
}

bool Navigator::room_below(double height_m) const {
  for (double d = 0.1; d <= height_m; d += map_.voxel()) {
    const Cell c = map_.cell(state_.position - Vec3{0.0, 0.0, d});
    if (!map_.inside(c) || map_.occupied(c)) return false;
  }
  return true;
}

// Vision often comes back a moment after the drone has given up, and the flow sensor does as soon as the floor is near enough.
bool Navigator::found_again(Trust trust) {
  constexpr double kHighEnoughM = 0.4;
  if (!landing_blind_ || rescues_ >= config_.max_rescues) return false;
  if (!usable() || !measures_movement(trust) || state_.landed) {
    found_since_ = -1.0;
    return false;
  }
  if (found_since_ < 0.0) found_since_ = now_;
  if (found_since_ - lost_at_ > config_.rescue_within_s) return false;
  return now_ - found_since_ > config_.found_again_s && matcher_.matched() && room_below(kHighEnoughM);
}

void Navigator::step_landing(Trust trust) {
  if (state_.landed && !state_.armed) {
    enter(aborted_ ? NavPhase::kAborted : NavPhase::kDone);
  } else if (in_phase() > config_.landing_timeout_s) {
    aborted_ = true;
    if (reason_.empty()) reason_ = "landing timed out";
    enter(NavPhase::kAborted);
  } else if (found_again(trust)) {
    ++rescues_;
    aborted_ = landing_blind_ = false;
    blind_since_ = guessing_since_ = -1.0;
    reason_ = {};
    follower_.hold(state_.position, state_.yaw);
    if (homing_) go_home_now();
    else head_home(HomeCause::kVision, "nearly had to land without a position");
  }
}

NavCommand Navigator::update(const VehicleState& state, Trust trust) {
  const double dt = std::clamp(state.time_s - now_, 0.0, 0.1);
  now_ = state.time_s;
  state_ = on_map(state);
  trust_ = trust;
  update_lamp(trust);
  if (!measures_movement(trust)) matcher_.moved_blindly(dt);
  react_to_trust(trust);
  const bool sinking = phase_ == NavPhase::kLanding && landing_blind_;
  if (sinking || (in_flight() && phase_ != NavPhase::kHolding && phase_ != NavPhase::kBackingOut)) {
    trail_.add(state_.position, trust != Trust::kLost);
    web_.add(state_.position, map_);
  }
  if (in_flight()) watch_link();
  if (in_flight()) watch_battery();
  switch (phase_) {
    case NavPhase::kWaitEstimate:
    case NavPhase::kArming: step_ground(trust); break;
    case NavPhase::kClimbing: step_climb(dt); break;
    case NavPhase::kGoing:
    case NavPhase::kReturning: step_travel(dt, trust); break;
    case NavPhase::kHolding: step_hold(trust); break;
    case NavPhase::kBackingOut: step_back_out(dt, trust); break;
    case NavPhase::kLanding: step_landing(trust); break;
    case NavPhase::kIdle:
    case NavPhase::kDone:
    case NavPhase::kAborted: break;
  }
  return command();
}

VehicleState Navigator::on_map(const VehicleState& raw) const {
  VehicleState out = raw;
  out.position = fix().to_map(raw.position);
  out.velocity = fix().turned(raw.velocity);
  out.yaw = wrap_angle(raw.yaw + fix().yaw);
  return out;
}

NavCommand Navigator::command() const {
  NavCommand out;
  out.phase = phase_;
  out.reason = reason_;
  out.lamp = lamp_;
  const Reference& want = follower_.reference();
  out.reference = {fix().from_map(want.position), fix().turned_back(want.velocity), wrap_angle(want.yaw - fix().yaw)};
  // Also while landing blind: the autopilot only takes the drone back if setpoints already arrive.
  out.stream_setpoint = in_flight() || phase_ == NavPhase::kArming || (phase_ == NavPhase::kLanding && landing_blind_);
  out.velocity_only = phase_ != NavPhase::kArming && !usable();
  // PX4 needs a steady setpoint stream before it accepts offboard mode.
  const bool warm = phase_ == NavPhase::kArming && in_phase() > 1.0;
  out.request_offboard = (warm || in_flight()) && !state_.offboard;
  out.request_arm = warm && state_.offboard && !state_.armed;
  out.request_land = phase_ == NavPhase::kLanding;
  return out;
}

}  // namespace buzz
