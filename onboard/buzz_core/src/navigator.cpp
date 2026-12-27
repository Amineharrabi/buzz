#include "buzz/navigator.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>

namespace buzz {
namespace {

double dot_xy(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y; }

}  // namespace

std::string_view to_string(NavPhase phase) {
  switch (phase) {
    case NavPhase::kWaitEstimate: return "wait_estimate";
    case NavPhase::kArming: return "arming";
    case NavPhase::kClimbing: return "climbing";
    case NavPhase::kIdle: return "idle";
    case NavPhase::kGoing: return "going";
    case NavPhase::kReturning: return "returning";
    case NavPhase::kFollowing: return "following";
    case NavPhase::kDocking: return "docking";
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
    : config_(config), map_(map), planner_(planner), follower_(config.follow), meeting_(config.meeting), docking_(config.docking), energy_(config.energy) {}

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
    case NavPhase::kFollowing:
    case NavPhase::kDocking:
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

bool Navigator::go_to(const Vec3& goal) { return set_goal(takeoff_ + rotate(from_yaw(home_yaw_), goal), {}); }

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
    if (cause == HomeCause::kBattery && meeting_.known()) called_home_to_ = meeting_.place().position;
  }
  if (homing_) return;
  homing_ = true;
  map_.allow_squeezing(true);
  if (goal_result_ == GoalResult::kActive) goal_result_ = GoalResult::kInterrupted;
  // Turning round between the guides of the dock would drag the drone over them. So first out of there, which takes about 3 s.
  const bool leaving_dock = phase_ == NavPhase::kClimbing && config_.dock_height_m > 0.0;
  if (phase_ != NavPhase::kHolding && phase_ != NavPhase::kBackingOut && !leaving_dock) go_home_now();  // otherwise it goes home after that
}

bool Navigator::resume() {
  if ((phase_ != NavPhase::kReturning && phase_ != NavPhase::kFollowing) || home_cause_ > HomeCause::kLinkLost) return false;
  homing_ = false;
  home_cause_ = HomeCause::kNone;
  reason_ = {};
  map_.allow_squeezing(false);
  follower_.hold(follower_.reference().position, follower_.reference().yaw);
  enter(NavPhase::kIdle);
  return true;
}

void Navigator::see_operator(const DockPlace& place) {
  if (!is_finite(place.position) || !is_finite(place.velocity) || !std::isfinite(place.yaw)) return;
  DockPlace on_map = place;
  on_map.position = fix().to_map(place.position);
  on_map.velocity = fix().turned(place.velocity);
  on_map.yaw = wrap_angle(place.yaw + fix().yaw);
  meeting_.see(on_map);
  if (phase_ == NavPhase::kDocking) docking_.update_place(on_map);
}

bool Navigator::see_step(std::uint32_t number, const Vec3& place) { return web_.walk_home_to(number, fix().to_map(place), map_); }

// The drone flies around them, but not when it follows: by the time it gets to where they are they have walked on, and Meeting keeps it clear of them.
void Navigator::put_operator_on_map(bool drone_follows) {
  const bool there = meeting_.fresh(now_) && (meeting_.place().standing || !drone_follows);
  map_.somebody_at(there ? std::optional(meeting_.body(now_)) : std::nullopt, meeting_.body_radius_m());
}

// The operator is no part of the building. On the map they would stand where they stood for seconds after they have walked on, and a chest straight
// ahead looks like a pane of glass. A ray that ends at them only shows that the way to them is free.
std::vector<VoxelMap::Ray> Navigator::without_operator(const Vec3& origin, const std::vector<VoxelMap::Ray>& rays) const {
  constexpr double kShort = 0.15, kAboveDock = 0.55;  // m. The head ends 0.45 m above the dock
  const Vec3 body = fix().from_map(meeting_.body(now_));
  std::vector<VoxelMap::Ray> out = rays;
  for (auto& ray : out) {
    if (!ray.hit || norm_xy(ray.end - body) > meeting_.body_radius_m() || ray.end.z - body.z > kAboveDock || body.z - ray.end.z > 0.9 * config_.dock_height_m) continue;
    const Vec3 way = ray.end - origin;
    const double far = norm(way), f = std::max(0.0, far - kShort) / std::max(1e-6, far);
    ray = {origin + Vec3{f * way.x, f * way.y, f * way.z}, false, false};
  }
  return out;
}

// Somebody walks towards the drone, is close, and nothing stands between them.
bool Navigator::in_their_way() const {
  constexpr double kWalks = 0.2, kSlack = 0.1;  // m/s towards the drone, more than anybody sways. And m, the map is only this exact
  if (!meeting_.fresh(now_) || meeting_.place().standing) return false;
  const Vec3 body = meeting_.body(now_), to = state_.position - body;
  const double far = norm_xy(to), edge = meeting_.body_radius_m() + kSlack;
  if (far > 1.5 * meeting_.reach_m() || dot_xy(meeting_.place().velocity, to) < kWalks * far) return false;
  return far < edge || map_.clear_line(state_.position, body + Vec3{to.x / far * edge, to.y / far * edge, state_.position.z - body.z});
}

// How much the way ahead leads towards the operator: 1 straight at them, 0 past them, -1 straight away.
double Navigator::leads_to_operator() const {
  constexpr double kAheadM = 0.5;
  const auto way = follower_.remaining_path();
  Vec3 ahead{};
  for (std::size_t i = 1; i < way.size() && norm_xy(ahead) < kAheadM; ++i) ahead = way[i] - state_.position;
  const Vec3 to = meeting_.body(now_) - state_.position;
  return dot_xy(ahead, to) / std::max(1e-6, norm_xy(ahead) * norm_xy(to));
}

// Turning the nose first would take two seconds, and by then a person has walked two metres. The drone has just looked the other way, but it only
// flies fast where the map is known.
bool Navigator::gives_way() const { return in_their_way() && leads_to_operator() < 0.5; }

Vec3 Navigator::bound_for() const { return follower_.arrived() || follower_.path().empty() ? state_.position : follower_.path().back(); }

// Close enough to leave the way it came and fly straight to the meeting point.
bool Navigator::near_operator() {
  if (!meeting_.fresh(now_) || norm(meeting_.place().position - state_.position) > config_.meet_within_m) return false;
  if (on_trail_ && in_their_way()) return true;  // the trail leads to them, and they are here already
  put_operator_on_map(true);
  const auto point = meeting_.straight_to(map_, state_, bound_for(), now_);
  const bool near = point && map_.seen_line(follower_.reference().position, *point);
  put_operator_on_map(near);
  return near;
}

// The way home ends where the operator was when it was planned.
void Navigator::watch_operator() {
  if (!meeting_.known() || phase_ != NavPhase::kReturning) return;
  if (near_operator()) {
    alone_since_ = -1.0;
    enter(NavPhase::kFollowing);
  } else if (norm(meeting_.place().position - home_end_) > config_.home_moved_m) {
    if (on_trail_) {
      retrace();
    } else {
      home_end_ = meeting_.place().position;
      goal_ = meeting_.point(map_, state_.position, now_).value_or(goal_);
      last_plan_ = -1e9;
    }
  }
}

// On to this place near the operator, or on to where it was going already. Returns true once it is there.
bool Navigator::keep_distance(const std::optional<Vec3>& point, double dt, Trust trust) {
  if (dt <= 0.0) return follower_.arrived();  // see update(). The follower would take it for standing still
  const Vec3 here = follower_.reference().position, them = meeting_.place().position;
  if (point && norm(*point - follower_.path().back()) > (in_their_way() ? 0.05 : 0.2)) {
    std::vector<Vec3> way{here, *point};
    if (!map_.clear_line(here, *point)) way.insert(way.begin() + 1, state_.position);  // it is free from where the drone is
    // The place goes along with them. If the drone slowed down in front of it, it would never get there.
    const Vec3 last = way.back() - way[way.size() - 2], walk = meeting_.place().standing ? Vec3{} : meeting_.place().velocity;
    const double moves_on = std::clamp(dot_xy(last, walk) / std::max(1e-6, norm(last)), 0.0, config_.follow_speed);
    follower_.start(std::move(way), follower_.reference().yaw, moves_on);
  }
  constexpr double kInView = 0.8;  // the way leads less than 37 degrees past them, and the camera sees 43 to each side
  const bool there = follower_.arrived(), hurries = !there && gives_way();
  // Away from them it does not turn round first, and towards them it need not look along every bend of its way.
  const double leads = !there && meeting_.fresh(now_) ? leads_to_operator() : 0.5;
  const bool watches = hurries || leads < 0.0 || leads > kInView;
  // Out of the way comes first. Weak vision is a little wrong, but standing still would be worse.
  const double speed = hurries || trust == Trust::kGood ? config_.follow_speed : config_.shaky_speed;
  follower_.update(dt, state_.position, state_.yaw, speed, &map_, !there && !watches, hurries ? config_.give_way_acceleration : 0.0);
  if (watches) follower_.face(std::atan2(them.y - state_.position.y, them.x - state_.position.x), dt);
  return there;
}

// Hovering between two goals, it steps aside as well.
void Navigator::step_idle(double dt, Trust trust) {
  if (!meeting_.known()) return;
  const auto point = in_their_way() ? meeting_.straight_to(map_, state_, bound_for(), now_) : std::nullopt;
  if (point || !follower_.arrived()) keep_distance(point, dt, trust);
}

// And on the way to a goal. The way there is planned anew once they have passed.
bool Navigator::steps_aside(double dt, Trust trust) {
  const auto point = phase_ == NavPhase::kGoing && in_their_way() ? meeting_.straight_to(map_, state_, bound_for(), now_) : std::nullopt;
  if (!point) return false;
  keep_distance(point, dt, trust);
  plan_anew();
  last_way_ = now_;
  return true;
}

// Keeps its distance, and nobody has to wait for it: once they stand still, it docks.
void Navigator::step_follow(double dt, Trust trust) {
  const bool fresh = meeting_.fresh(now_), stands = meeting_.place().standing;
  if (fresh) alone_since_ = -1.0;
  else if (alone_since_ < 0.0) alone_since_ = now_;
  if (energy_.must_land(now_)) {
    land_because(stands ? "the battery ran low before it could dock" : "the battery ran low before the operator stood still");
    return;
  }
  if (alone_since_ >= 0.0 && now_ - alone_since_ > config_.wait_s) {
    land_because("the operator was not where they were last known to be");
    return;
  }
  if (fresh && !stands) dockings_ = 0;  // one that ended because they walked on was no failure
  const auto point = fresh ? meeting_.straight_to(map_, state_, bound_for(), now_) : std::nullopt;
  if (fresh && !point && meeting_.point(map_, state_.position, now_)) {  // around a corner, or around the operator
    constexpr double kAtTheEnd = 0.3;
    const bool trail_ends_here = norm(state_.position - meeting_.place().position) < meeting_.reach_m() + kAtTheEnd;
    go_home_now();
    if (trail_ends_here) on_trail_ = false;  // then only a planned way leads on
    return;
  }
  if (!keep_distance(point, dt, trust)) return;
  const Vec3 to = meeting_.place().position - state_.position;
  const bool in_place = norm(state_.position - follower_.reference().position) < config_.arrive_m;
  if (turn_to(std::atan2(to.y, to.x), dt) && in_place && meeting_.ready(now_) && trust != Trust::kLost) start_docking();
}

// Only from the front, and only with room to back off and to wait: Docking knows no map. Otherwise the drone stays near the operator, until they turn
// round or the battery runs low.
void Navigator::start_docking() {
  if (dockings_ >= config_.max_dockings) {
    land_because("could not dock");
    return;
  }
  const auto room = meeting_.room_in_front(map_, state_.position, config_.docking.wait_m, config_.docking.hold_m);
  if (!room) return;
  ++dockings_;
  docking_.start(meeting_.place(), state_, *room);
  dock_command_ = {docking_.phase(), follower_.reference(), false};
  enter(NavPhase::kDocking);
}

void Navigator::step_dock(Trust trust) {
  dock_command_ = docking_.update(state_, trust);
  // Whoever takes over goes on from where the drone is, and as fast as it was: the operator may be on their way towards it.
  follower_.take_over(dock_command_.reference);
  if (dock_command_.request_land) {
    docked_ = true;
    enter(NavPhase::kLanding);
  } else if (dock_command_.phase == DockPhase::kGaveUp && lands_next_) {
    enter(NavPhase::kLanding);
  } else if (dock_command_.phase == DockPhase::kGaveUp) {
    alone_since_ = -1.0;
    enter(NavPhase::kFollowing);
  }
}

double Navigator::way_home_m() const {
  if (phase_ == NavPhase::kFollowing || phase_ == NavPhase::kDocking) return norm(meeting_.place().position - state_.position);
  if (phase_ == NavPhase::kReturning && (on_trail_ || way_found_)) return follower_.remaining_m();
  const double way = web_.way_home_m();
  return std::isfinite(way) ? way : trail_.length();
}

void Navigator::watch_battery() {
  const bool empty = energy_.empty(now_), low = energy_.must_land(now_);
  // The reserve is for the way to where the operator was. If they walk on, the drone could follow them until its motors stop.
  const bool called_home = phase_ == NavPhase::kReturning && home_cause_ == HomeCause::kBattery && meeting_.known();
  const bool home_walks = called_home && norm(meeting_.place().position - called_home_to_) > config_.home_moved_m;
  if (phase_ == NavPhase::kDocking && (empty || low)) docking_.leave("the battery ran low");  // not down in front of the chest. step_follow lands it, further away
  else if (empty) land_because("battery empty");
  else if (low && blocked_ways_ > 0) land_because("no way home before the battery ran low");
  else if (low && home_walks) land_because("the operator walked on until the battery ran low");
  else if (home_cause_ != HomeCause::kBattery && energy_.must_go_home(now_, way_home_m())) head_home(HomeCause::kBattery, "just enough battery left to get home");
}

void Navigator::watch_link() {
  if (heard_s_ >= 0.0 && !homing_ && now_ - heard_s_ > config_.link_patience_s) head_home(HomeCause::kLinkLost, "radio link lost");
}

void Navigator::go_home_now() {
  goal_ = home_ + Vec3{0.0, 0.0, config_.height_m};
  if (meeting_.known()) {
    goal_ = meeting_.point(map_, state_.position, now_).value_or(meeting_.place().position);
    home_end_ = meeting_.place().position;
  }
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
  if (phase_ == NavPhase::kDocking) {  // away from the chest first. That takes two seconds
    docking_.leave("asked to land");
    lands_next_ = true;
  } else {
    enter(NavPhase::kLanding);
  }
  return true;
}

void Navigator::see(const Vec3& origin, const std::vector<VoxelMap::Ray>& picture, bool dusty) {
  const bool operator_in_it = meeting_.fresh(now_) && norm(meeting_.place().position - state_.position) < config_.meet_within_m + 2.0;
  const std::vector<VoxelMap::Ray> rays = operator_in_it ? without_operator(origin, picture) : picture;
  if (!in_flight() && phase_ != NavPhase::kLanding) {
    map_.insert(origin, rays, dusty);
    return;
  }
  // In front of the operator it sees little else than them, and the dock must not seem to jump.
  if (phase_ == NavPhase::kDocking) matcher_.skip(origin, trust_);
  else matcher_.match(map_, origin, rays, trust_);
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
  } else if (phase_ == NavPhase::kDocking) {
    // At full power it blinds the cameras 10 cm in front of a bright board. Further away the board gets less light, with the square of the distance.
    // The brightness of the picture says nothing here: in dust it is bright, and yet the board vanishes in the haze without the lamp.
    const double away = std::max(docking_.offset().x, 0.0) / config_.dock_lamp_m, most = std::clamp(config_.dock_lamp + away * away, 0.0, 1.0);
    lamp_ = std::clamp(most, lamp_ - 0.02, lamp_ + 0.02);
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
  follower_.hold(usable() ? state_.position : follower_.reference().position, state_.yaw);
  look_to_ = usable() ? std::optional(yaw_with_most_to_see()) : std::nullopt;
  enter(NavPhase::kHolding);
}

void Navigator::back_out() {
  if (goal_result_ == GoalResult::kActive) goal_result_ = GoalResult::kInterrupted;
  auto path = trail_.way_to_trusted(config_.back_out_margin_m);
  path.insert(path.begin(), follower_.reference().position);
  // Never back down to the floor: the trail starts there.
  while (path.size() > 1 && path.back().z < home_.z + 0.5) path.pop_back();
  // Nor into the operator: a trail from the dock starts at their chest, and the drone has looked the other way since.
  const auto at_the_operator = [&](const Vec3& p) { return norm(p - takeoff_) < meeting_.reach_m() || norm(p - meeting_.place().position) < meeting_.reach_m(); };
  if (meeting_.known()) path.erase(std::find_if(path.begin() + 1, path.end(), at_the_operator), path.end());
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
    if (in_time_to_leave_dock()) return;  // first away from the chest. That needs no position, only a speed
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

void Navigator::step_hold(double dt, Trust trust) {
  // As slowly as anywhere else: a drone without vision that snaps round finds nothing again.
  if (look_to_) turn_to(*look_to_, dt);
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
    takeoff_ = state_.position;
    home_ = takeoff_ - Vec3{0.0, 0.0, config_.dock_height_m};
    home_yaw_ = state_.yaw;
    follower_.hold(takeoff_, home_yaw_);
    map_.restart_at(home_);
    matcher_.restart();
    // If arming was broken off before, the drone may have been carried elsewhere since, and the operator's steps count from 0 again.
    trail_ = Trail{};
    web_ = FlownWeb{};
    trail_.add(takeoff_);
    web_.add(takeoff_, map_);
    // In the dock, drone and operator are in the same place. That is the last thing the drone knows of them if the radio never works.
    if (config_.dock_height_m > 0.0) meeting_.see({now_, takeoff_, home_yaw_, {}, 0.0, false});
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
  climb_height_ = std::max(0.0, state_.position.z - takeoff_.z);
  enter(NavPhase::kClimbing);
}

void Navigator::step_climb(double dt) {
  const double rise = hover_height() - config_.dock_height_m;
  climb_height_ = std::min(rise, climb_height_ + config_.climb_speed * dt);
  // Out of the dock and away from the operator's face, before anything else.
  const double most = config_.dock_height_m > 0.0 ? config_.leave_dock_m : 0.0;
  // Not while the motors are still spinning up, which takes a second or more: it would drag the drone over the guides of the dock.
  // But as soon as it is out of them it has to get away: the air in front of the chest pushes it back towards the board.
  const bool out = left_dock_m_ > 0.0 || state_.position.z - takeoff_.z > config_.guides_m;
  if (most > 0.0 && out) left_dock_m_ = std::min(most, std::max(left_dock_m_, config_.first_step_m) + config_.climb_speed * dt);
  const Vec3 ahead{std::cos(home_yaw_), std::sin(home_yaw_), 0.0};
  const Vec3 wanted = takeoff_ + Vec3{left_dock_m_ * ahead.x, left_dock_m_ * ahead.y, climb_height_};
  follower_.hold(wanted, home_yaw_);
  if (norm_xy(state_.position - wanted) > config_.takeoff_wander_m) {
    land_because("the position ran away during takeoff");
  } else if (climb_height_ >= rise && left_dock_m_ >= most && norm(state_.position - wanted) < 0.08) {
    climbed_ = true;
    if (homing_) go_home_now();
    else enter(NavPhase::kIdle);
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
  if (meeting_.known()) {
    // The last places are where the operator stands. Stop before them.
    home_end_ = meeting_.place().position;
    std::optional<Vec3> too_near;
    while (way.size() > 1 && norm(way.back() - home_end_) < meeting_.reach_m()) {
      too_near = way.back();
      way.pop_back();
    }
    if (too_near && norm(way.back() - home_end_) > meeting_.reach_m()) way.push_back(meeting_.edge(way.back(), *too_near));
  } else {
    // The first place is on the floor. Stop above it.
    while (way.size() > 1 && norm(way.back() - home_) < config_.height_m * 0.9) way.pop_back();
    way.push_back(home_ + Vec3{0.0, 0.0, config_.height_m});
  }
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
  return !goal_yaw_ || homing_ || turn_to(*goal_yaw_, dt);
}

bool Navigator::turn_to(double wanted, double dt) {
  if (std::abs(wrap_angle(wanted - state_.yaw)) < config_.facing_rad) return true;
  const double most = config_.follow.turn_rate * dt;
  const double yaw = follower_.reference().yaw;
  follower_.hold(follower_.reference().position, wrap_angle(yaw + std::clamp(wrap_angle(wanted - yaw), -most, most)));
  return false;
}

void Navigator::step_travel(double dt, Trust trust) {
  if (steps_aside(dt, trust)) return;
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
  const bool hurries = !ignore_map_ && gives_way();
  const double speed = hurries ? config_.follow_speed : trust == Trust::kGood && !ignore_map_ ? config_.cruise_speed : config_.shaky_speed;
  follower_.update(dt, state_.position, state_.yaw, speed, ignore_map_ ? nullptr : &map_, !ignore_map_ && !hurries, hurries ? config_.give_way_acceleration : 0.0);
  // The goal may have been moved to the nearest free spot, so arriving means the end of the path.
  const bool there = follower_.arrived() && way_found_ && !planning_ && norm(state_.position - follower_.reference().position) < config_.arrive_m;
  const bool trail_done = on_trail_ && follower_.arrived();
  if ((!there && !trail_done) || !face_goal(dt)) {
    arrived_since_ = -1.0;
    return;
  }
  if (arrived_since_ < 0.0) arrived_since_ = now_;
  if (now_ - arrived_since_ < config_.arrive_hold_s) return;
  if (homing_ && meeting_.known()) {
    alone_since_ = -1.0;
    enter(NavPhase::kFollowing);
  } else if (homing_) {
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
  if ((state_.landed || docked_) && !state_.armed) {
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
  // Leaving the dock without a position is the only time that it is under way and does not know where.
  if (sinking || (in_flight() && phase_ != NavPhase::kHolding && phase_ != NavPhase::kBackingOut && (usable() || phase_ != NavPhase::kDocking))) {
    trail_.add(state_.position, trust != Trust::kLost);
    web_.add(state_.position, map_);
  }
  if (in_flight()) watch_link();
  if (in_flight()) watch_battery();
  if (meeting_.known()) put_operator_on_map(phase_ == NavPhase::kFollowing);
  watch_operator();
  // The pilot also calls for every depth picture, with the state it already had. Nothing has moved since, and the follower takes that for standing still.
  // While somebody walks, new paths begin several times a second, and each of them would begin at rest. Without an operator this is as it always was.
  if (dt <= 0.0 && meeting_.known() && (phase_ == NavPhase::kFollowing || phase_ == NavPhase::kReturning)) return command();
  switch (phase_) {
    case NavPhase::kWaitEstimate:
    case NavPhase::kArming: step_ground(trust); break;
    case NavPhase::kClimbing: step_climb(dt); break;
    case NavPhase::kGoing:
    case NavPhase::kReturning: step_travel(dt, trust); break;
    case NavPhase::kFollowing: step_follow(dt, trust); break;
    case NavPhase::kDocking: step_dock(trust); break;
    case NavPhase::kHolding: step_hold(dt, trust); break;
    case NavPhase::kBackingOut: step_back_out(dt, trust); break;
    case NavPhase::kLanding: step_landing(trust); break;
    case NavPhase::kIdle: step_idle(dt, trust); break;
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
  const Reference& want = phase_ == NavPhase::kDocking ? dock_command_.reference : follower_.reference();
  out.reference = {fix().from_map(want.position), fix().turned_back(want.velocity), wrap_angle(want.yaw - fix().yaw)};
  // Also while landing blind: the autopilot only takes the drone back if setpoints already arrive.
  out.stream_setpoint = in_flight() || phase_ == NavPhase::kArming || (phase_ == NavPhase::kLanding && landing_blind_);
  out.velocity_only = phase_ != NavPhase::kArming && !usable();
  // PX4 needs a steady setpoint stream before it accepts offboard mode.
  const bool warm = phase_ == NavPhase::kArming && in_phase() > 1.0;
  out.request_offboard = (warm || in_flight()) && !state_.offboard;
  out.request_arm = warm && state_.offboard && !state_.armed;
  out.request_land = phase_ == NavPhase::kLanding && !docked_;
  out.request_stop = phase_ == NavPhase::kLanding && docked_;
  return out;
}

}  // namespace buzz
