#include "buzz/docking.hpp"

#include <algorithm>
#include <cmath>

namespace buzz {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr std::string_view kTooNear = "too near the chest";

Vec3 scaled(const Vec3& v, double f) { return {v.x * f, v.y * f, v.z * f}; }
double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 ahead_of(double yaw) { return {std::cos(yaw), std::sin(yaw), 0.0}; }
Pose level_pose(const VehicleState& s) { return {s.position, from_yaw(s.yaw)}; }

// How far something still gets whose speed fades.
double fading(double seconds, double memory_s) { return memory_s * (1.0 - std::exp(-seconds / memory_s)); }

}  // namespace

std::string_view to_string(DockPhase phase) {
  switch (phase) {
    case DockPhase::kApproach: return "approach";
    case DockPhase::kSearch: return "search";
    case DockPhase::kAlign: return "align";
    case DockPhase::kAbove: return "above";
    case DockPhase::kDown: return "down";
    case DockPhase::kDocked: return "docked";
    case DockPhase::kBackOff: return "back_off";
    case DockPhase::kGaveUp: return "gave_up";
  }
  return "unknown";
}

Docking::Docking(DockConfig config) : config_(std::move(config)), estimate_(config_.estimate) {}

void Docking::enter(DockPhase phase) {
  phase_ = phase;
  phase_start_ = now_;
  steady_since_ = ready_since_ = -1.0;
}

void Docking::start(const DockPlace& place, const VehicleState& state, double wait_m) {
  *this = Docking(config_);
  wait_m_ = std::clamp(wait_m, config_.hold_m, config_.wait_m);
  place_ = place;
  state_ = state;
  now_ = state.time_s;
  reference_ = {state.position, {}, state.yaw};
  history_.add(state.time_s, level_pose(state));
  estimate_.restart(place.yaw);
  dock_ = where_is_dock();
  enter(DockPhase::kApproach);
}

void Docking::see(const MarkerSeen& marker, const VehicleState& state) {
  constexpr double kSameMoment = 0.005;
  if (marker.time_s <= jumped_s_) return;  // taken in a frame that no longer exists
  const auto eye = std::abs(state.time_s - marker.time_s) < kSameMoment ? std::optional(level_pose(state)) : history_.at(marker.time_s);
  if (eye && is_finite(eye->position)) estimate_.see(marker, *eye);
}

void Docking::update_place(const DockPlace& place) {
  if (!is_finite(place.position) || !is_finite(place.velocity) || !std::isfinite(place.yaw)) return;
  if (place.time_s <= jumped_s_ || (place_ && place.time_s < place_->time_s)) return;
  place_ = place;
}

// The estimate is corrected in one step, for example when vision comes back. The operator has not moved, so everything known
// about them is moved along, and the drone still knows which way is out.
bool Docking::notice_jump(const VehicleState& state) {
  constexpr double kUnsureSpeed = 1.0, kUnsureTurn = 3.0;  // what a drone may do unseen between two states, m/s and rad/s
  if (!state_.estimate_valid || !state.estimate_valid || !is_finite(state_.position) || !is_finite(state.position)) return false;
  const double dt = std::max(0.0, state.time_s - state_.time_s);
  const double step = norm(state.position - state_.position - scaled(state_.velocity, dt)), turn = std::abs(wrap_angle(state.yaw - state_.yaw));
  if (step < config_.jump_m + kUnsureSpeed * dt && turn < config_.jump_rad + kUnsureTurn * dt) return false;
  const Pose from = level_pose(state_), to = level_pose(state);
  const double turned = wrap_angle(state.yaw - state_.yaw);
  const auto carried = [&](const Vec3& p) { return to.position + rotate(from_yaw(turned), p - from.position); };
  estimate_.carry(from, to);
  rest_ = carried(rest_);
  reference_ = {carried(reference_.position), rotate(from_yaw(turned), reference_.velocity), wrap_angle(reference_.yaw + turned)};
  if (place_) {
    place_->position = carried(place_->position);
    place_->velocity = rotate(from_yaw(turned), place_->velocity);
    place_->yaw = wrap_angle(place_->yaw + turned);
    yaw_at_start_ = wrap_angle(yaw_at_start_ + turned);
  }
  from_place_.position = rotate(from_yaw(turned), from_place_.position);
  history_ = PoseHistory{};
  jumped_s_ = state.time_s;
  return true;
}

// By the markers as long as they were seen lately. Otherwise the station says how the operator has moved since.
DockFix Docking::where_is_dock() const {
  constexpr double kLatelyS = 2.0, kFurthestS = 1.0;
  if (near() || (estimate_.found() && marker_age() < kLatelyS)) return estimate_.at(now_);
  if (!place_) return dock_;
  DockFix out;
  const double age = std::clamp(now_ - place_->time_s, 0.0, kFurthestS);
  out.velocity = place_->standing ? Vec3{} : place_->velocity;
  out.position = place_->position + scaled(out.velocity, age) + from_place_.position;
  out.yaw = wrap_angle(place_->yaw + from_place_.yaw);
  out.sigma_m = place_->sigma_m;
  return out;
}

// The station says so. Whoever only shifts their feet stands again a moment later.
bool Docking::walks_on() const { return place_ && !place_->standing && norm_xy(place_->velocity) > config_.moving_speed; }

// Anything that makes it wrong to be near the body.
std::string_view Docking::danger() const {
  if (!usable()) return "position lost";
  if (jumped_) return "the position jumped";
  if (place_ && !place_->standing) return "the operator does not stand";
  if (!near()) return {};
  if (estimate_.breaks() != breaks_) return "the dock is suddenly elsewhere";
  if (norm_xy(dock_.velocity) > config_.moving_speed) return "the dock moves";
  if (norm(dock_.position - rest_) > config_.moved_m + 2.0 * dock_.sigma_m) return "the dock has moved";
  if (place_ && std::abs(wrap_angle(place_->yaw - yaw_at_start_)) > config_.turned_rad) return "the operator has turned";
  // On the way down the markers leave the picture. That takes less than a second, and has its own time limit.
  if (phase_ != DockPhase::kDown && marker_age() > config_.lost_s) return "no marker in sight";
  if (offset().x < -config_.too_near_m) return kTooNear;
  return {};
}

void Docking::begin_try() {
  ++tries_;
  breaks_ = estimate_.breaks();
  rest_ = dock_.position;
  yaw_at_start_ = place_ ? place_->yaw : 0.0;
  out_ = std::max(config_.hold_m, offset().x);
  up_ = config_.over_m;
  closing_ = false;
  enter(DockPhase::kAlign);
}

void Docking::back_off(std::string_view reason, double to_m) {
  reason_ = reason;
  if (reason == kTooNear) wall_ = felt_wall_;
  back_to_m_ = tries_ >= config_.max_tries ? wait_m_ : to_m;
  if (usable()) reference_.position = state_.position;  // from where the drone is, not from where it should be
  reference_.velocity = {};
  enter(DockPhase::kBackOff);
}

void Docking::leave(std::string_view reason) {
  if (phase_ == DockPhase::kGaveUp || phase_ == DockPhase::kDocked || no_return()) return;
  if (phase_ == DockPhase::kBackOff && tries_ >= config_.max_tries) return;  // on its way out already
  tries_ = config_.max_tries;
  back_off(reason, wait_m_);
}

// Moves the drone straight away from the chest until it is this far out, and keeps pace with an operator who follows.
// Returns true while it is far enough. Without a position it only counts on the setpoint and its speed.
bool Docking::keep_away(double dt, double distance_m) {
  const Vec3 away = ahead_of(dock_.yaw);
  const double follows = std::max(0.0, dot(dock_.velocity, away)), fastest = std::min(config_.most_back_off_speed, config_.back_off_speed + follows);
  const double here = to_dock(dock_, usable() ? state_.position : reference_.position).x;
  const double missing = distance_m + follows * config_.lag_s - here;
  // As far ahead of the drone as it lags. The part across stays as it was.
  const double ahead = std::min(missing, fastest * config_.lag_s);
  const double speed = missing > fastest * config_.lag_s ? fastest : follows;
  const Vec3 at = offset();
  if (usable() && at.z < config_.guide_top_m && norm_xy(at) < config_.guide_room_m) {
    reference_.velocity = {};  // between the guides the only way out is up, and that is 2.5 cm
  } else if (missing <= 0.0) {
    reference_.velocity = scaled(away, follows);
    reference_.position = reference_.position + scaled(reference_.velocity, dt);
  } else if (usable()) {
    reference_.velocity = scaled(away, speed);
    reference_.position = reference_.position + scaled(away, dot(state_.position - reference_.position, away) + ahead);
  } else {
    reference_.velocity = scaled(away, fastest);
    reference_.position = reference_.position + scaled(reference_.velocity, dt);
  }
  // Up only out of the guides, and never higher than on the way in.
  const double low = config_.over_m - to_dock(dock_, reference_.position).z;
  if (usable() && low > 0.0 && dt > 0.0) {
    reference_.velocity.z = std::min(low / dt, config_.near_speed);
    reference_.position.z += reference_.velocity.z * dt;
  }
  return here > distance_m - config_.arrive_m;
}

void Docking::move_reference(double dt, const Vec3& target, const Vec3& velocity, double speed) {
  const Vec3 gap = target - reference_.position;
  const double far = norm(gap), most = (speed + norm(velocity)) * dt;
  if (far <= most || far < 1e-9) {
    reference_.position = target;
    reference_.velocity = velocity;
  } else {
    reference_.velocity = scaled(gap, (speed + norm(velocity)) / far);
    reference_.position = reference_.position + scaled(gap, most / far);
  }
}

void Docking::face(double dt, double yaw) {
  const double most = config_.turn_rate * dt;
  reference_.yaw = wrap_angle(reference_.yaw + std::clamp(wrap_angle(yaw - reference_.yaw), -most, most));
}

// To a place in the dock's frame about a metre out, around the operator if need be and never closer on the way.
void Docking::go_far(double dt, const Vec3& place) {
  constexpr double kChest = 0.12;  // the circle is around the body, not around the dock
  const Vec3 here = to_dock(dock_, reference_.position);
  const double far = std::hypot(here.x + kChest, here.y), side = std::atan2(here.y, here.x + kChest);
  const double want_far = std::hypot(place.x + kChest, place.y), want_side = std::atan2(place.y, place.x + kChest);
  Vec3 next = place;
  if (std::abs(wrap_angle(side - want_side)) > 0.3) {
    const double nearer = want_side + std::clamp(wrap_angle(side - want_side), -kPi, kPi) * (far < 0.9 * want_far ? 1.0 : 0.8);
    next = {want_far * std::cos(nearer) - kChest, want_far * std::sin(nearer), place.z};
  }
  move_reference(dt, from_dock(dock_, next), {}, config_.far_speed);
  const Vec3 to = dock_.position - state_.position;
  face(dt, std::atan2(to.y, to.x));
}

// Close to the dock the setpoint sways with it, and runs ahead by as much as the drone lags.
void Docking::go_near(double dt, const Vec3& place, const Vec3& velocity) {
  const DockFix soon = estimate_.at(now_ + config_.lag_s);
  Vec3 want = place + lean();
  want.x += config_.stiffer * std::max(0.0, place.x - offset().x);
  want.x = std::max(want.x, 0.0);  // never closer to the body than the dock
  const DockFix around{soon.middle + scaled(soon.position - soon.middle, config_.follow), dock_.yaw, {}, {}, 0.0};
  const Vec3 speed = scaled(dock_.velocity, config_.follow) + rotate(from_yaw(dock_.yaw), velocity);
  move_reference(dt, from_dock(around, want), speed, config_.correct_speed);
  face(dt, wrap_angle(dock_.yaw + kPi));
}

// Compares how the drone moves with how it should, given its setpoint and the gains of the autopilot.
void Docking::feel_push(double dt) {
  if (dt <= 0.0) return;  // the pilot also calls after every depth picture, with the state it already had. That is no news of a push
  if (out_ >= config_.ledge_m) {
    thrust_ = push_ = {};
    own_speed_ = state_.velocity;
    return;
  }
  const double heeds = std::max(0.0, 1.0 - config_.lag_s * config_.position_gain);  // so much of the wanted speed explains the measured lag
  const Vec3 speed = scaled(reference_.position - state_.position, config_.position_gain) + scaled(reference_.velocity, heeds);
  thrust_ = thrust_ + scaled(scaled(speed - state_.velocity, config_.speed_gain) - thrust_, std::min(1.0, dt / config_.tilt_s));
  const double rate = 1.0 / config_.feel_s;
  const Vec3 slip = state_.velocity - own_speed_;
  own_speed_ = own_speed_ + scaled(thrust_ + push_ + scaled(slip, 2.0 * rate), dt);
  push_ = push_ + scaled(slip, rate * rate * dt);
  felt_wall_ = std::max(felt_wall_, -rotate(from_yaw(-dock_.yaw), push_).x);
}

// How far the setpoint has to be off to hold against the push, in the dock's frame. What pushed once in front of this chest does so again.
Vec3 Docking::lean() const {
  const Vec3 against = rotate(from_yaw(-dock_.yaw), scaled(push_, -1.0 / (config_.position_gain * config_.speed_gain)));
  const double wall = offset().x < config_.wall_from_m ? wall_ / (config_.position_gain * config_.speed_gain) : 0.0;
  return {std::clamp(std::max(against.x, wall), -config_.most_lean_in_m, config_.most_lean_m), std::clamp(against.y, -config_.most_lean_m, config_.most_lean_m), 0.0};
}

void Docking::watch_rest(double dt) {
  const double f = 1.0 - std::exp(-dt / config_.rest_memory_s);
  rest_ = rest_ + scaled(dock_.position - rest_, f);
}

// The drone in the dock's frame a moment from now, if both go on as they do.
Vec3 Docking::error_after(double seconds) const {
  const Vec3 then = state_.position + scaled(state_.velocity, fading(seconds, config_.drift_memory_s));
  return to_dock(estimate_.at(now_ + seconds), then);
}

// Keeps a little more than swings_to() looks back on.
void Docking::remember_offset() {
  if (!near()) {
    been_.clear();
    return;
  }
  been_.emplace_back(now_, offset());
  while (been_.size() > 2 && been_[1].first <= now_ - 2.0 * config_.swing_s) been_.pop_front();
}

Vec3 Docking::offset_before(double seconds) const {
  const double when = now_ - seconds;
  for (std::size_t i = been_.size() - 1; i > 0; --i) {
    const auto& [t0, from] = been_[i - 1];
    const auto& [t1, to] = been_[i];
    if (t0 <= when) return from + scaled(to - from, std::clamp((when - t0) / std::max(1e-6, t1 - t0), 0.0, 1.0));
  }
  return been_.front().second;
}

// Where it will be over the dock once it is between the guides, by the way it has just been moving and its setpoint. Nothing until it has watched for
// long enough.
std::optional<Vec3> Docking::swings_to() const {
  if (been_.empty() || now_ - been_.front().first < 2.0 * config_.swing_s) return std::nullopt;
  const Vec3 at = offset();
  const Vec3 lately = scaled(at - offset_before(config_.swing_s), config_.swing_lately);
  const Vec3 before = scaled(at - offset_before(2.0 * config_.swing_s), config_.swing_before);
  return at + lately - before + scaled(wanted() - at, config_.swing_to_setpoint);
}

bool Docking::on_line(double out, double factor) const {
  const Vec3 at = offset();
  const double allowed = factor * (config_.funnel_m + config_.funnel_slope * std::max(0.0, out));
  return std::abs(at.y) < allowed && std::abs(at.z - up_) < allowed;
}

void Docking::step_approach(double dt) {
  const Vec3 spot{wait_m_, 0.0, config_.over_m};
  go_far(dt, spot);
  const double nose = std::abs(wrap_angle(state_.yaw - reference_.yaw));
  if (norm(offset() - spot) < config_.arrive_m && nose < 0.2) enter(DockPhase::kSearch);
  else if (in_phase() > config_.approach_s) back_off("did not get to the waiting point", wait_m_);
}

// The station may be wrong by a few tenths of a metre, and the marker can just about be read from the waiting point.
void Docking::step_search(double dt) {
  if (sees_dock()) {
    begin_try();
    return;
  }
  const double nearer = std::max(config_.hold_m, wait_m_ - config_.search_nearer_m), aside = config_.search_aside_m;
  const std::array<Vec3, 4> spots{
      Vec3{wait_m_, 0.0, config_.over_m}, {nearer, 0.0, config_.over_m}, {nearer, aside, config_.over_m}, {nearer, -aside, config_.over_m}};
  go_far(dt, spots[static_cast<std::size_t>(in_phase() / config_.search_dwell_s) % spots.size()]);
  if (in_phase() < config_.search_s) return;
  ++tries_;
  back_off("no marker found", wait_m_);
}

void Docking::step_align(double dt) {
  const bool sure = estimate_.sigma_m() < (out_ > config_.ledge_m ? config_.align_sigma_m : config_.go_sigma_m);
  const bool may_go = sees_dock() && on_line(out_, 1.0) && offset().x < out_ + config_.most_behind_m;
  double speed = 0.0;
  if (!closing_) {
    if (may_go) speed = std::min(config_.far_speed, std::sqrt(2.0 * config_.near_braking * std::max(0.0, out_ - config_.hold_m)) + 0.02);
    out_ = std::max(config_.hold_m, out_ - speed * dt);
    const bool holds = may_go && sure && out_ <= config_.hold_m && std::abs(offset().x - out_) < config_.arrive_m;
    if (!holds) steady_since_ = -1.0;
    else if (steady_since_ < 0.0) steady_since_ = now_;
    closing_ = holds && now_ - steady_since_ >= config_.hold_s;
  } else {
    if (may_go && sure) speed = std::min(config_.near_speed, std::sqrt(2.0 * config_.near_braking * std::max(0.0, out_ - config_.stand_off_m)) + 0.02);
    out_ = std::max(config_.stand_off_m, out_ - speed * dt);
    if (sees_dock() && !on_line(out_, config_.off_line)) {
      back_off("too far beside the line", config_.hold_m);
      return;
    }
  }
  const Vec3 spot{out_, 0.0, config_.over_m};
  go_near(dt, spot, {-speed, 0.0, 0.0});
  if (closing_ && out_ <= config_.stand_off_m) enter(DockPhase::kAbove);
  else if (in_phase() > config_.align_s) back_off("did not get onto the line", config_.hold_m);
}

// If it goes down now, it comes down in the middle.
bool Docking::lands_right() const {
  const auto swing = swings_to();
  return sees_dock() && swing && norm_xy(*swing - Vec3{config_.aim_out_m, 0.0, 0.0}) < config_.go_error_m && estimate_.sigma_m() < config_.go_sigma_m &&
         std::abs(offset().z - config_.above_m) < config_.go_height_m;
}

// Without a marker in the picture it moves outwards, where the cameras see more of the board. Otherwise it creeps in: sway and drift often
// bring it to the right place earlier, but a dock that stands still does not come to the drone.
void Docking::step_above(double dt) {
  if (!sees_dock()) out_ = std::min(config_.ledge_m, out_ + config_.near_speed * dt);
  else out_ = std::max(config_.aim_out_m, out_ - (out_ > config_.stand_off_m ? config_.near_speed : config_.creep_speed) * dt);
  up_ = std::max(config_.above_m, up_ - config_.near_speed * dt);
  const Vec3 spot{out_, 0.0, up_};
  go_near(dt, spot, {});
  if (lands_right()) {
    sinking_s_ = now_;
    enter(DockPhase::kDown);
  } else if (in_phase() > config_.above_s) {
    back_off("no good moment above the ledge", config_.hold_m);
  }
}

void Docking::step_down(double dt) {
  const double height = offset().z;
  go_near(dt, {config_.aim_out_m, 0.0, height}, {});
  // The setpoint has to be as far below the drone as it lags, or it sinks too slowly.
  reference_.position.z = dock_.position.z + std::max(-config_.press_m, height - config_.down_speed * config_.lag_s);
  reference_.velocity.z = -config_.down_speed;
  if (state_.velocity.z < -0.03) sinking_s_ = now_;
  const bool stalled = state_.landed || now_ - sinking_s_ > config_.stalled_s;
  if (height < -config_.missed_m) {
    back_off("missed the ledge", wait_m_);
  } else if (height < config_.touch_m || (height < config_.seated_m && stalled)) {
    enter(DockPhase::kDocked);
  } else if (in_phase() > config_.down_s) {
    back_off("did not get down", config_.hold_m);
  } else if (!no_return()) {
    const double left_s = std::max(0.0, height - config_.guide_top_m) / config_.down_speed;
    if (norm_xy(error_after(left_s)) > config_.off_ledge_m) back_off("would miss the ledge", config_.hold_m);
  }
}

void Docking::step_back_off(double dt) {
  const bool there = keep_away(dt, back_to_m_);
  if (!danger().empty()) ready_since_ = -1.0;
  else if (ready_since_ < 0.0) ready_since_ = now_;
  if (there && tries_ >= config_.max_tries) {
    enter(DockPhase::kGaveUp);
  } else if (there && ready_since_ >= 0.0 && now_ - ready_since_ > config_.ready_s) {
    if (back_to_m_ >= wait_m_) {
      estimate_.restart(where_is_dock().yaw);
      enter(DockPhase::kSearch);
    } else if (sees_dock()) {
      begin_try();
    } else {
      back_to_m_ = wait_m_;
    }
  } else if (in_phase() > config_.not_ready_s || (walks_on() && in_phase() > config_.walks_on_s && offset().x > config_.ledge_m)) {
    enter(DockPhase::kGaveUp);
  }
}

DockCommand Docking::update(const VehicleState& state, Trust trust) {
  const double dt = std::clamp(state.time_s - now_, 0.0, 0.1);
  if (phase_ == DockPhase::kGaveUp && !place_) reference_ = {state.position, {}, state.yaw};  // never started
  jumped_ = notice_jump(state);
  now_ = state.time_s;
  state_ = state;
  trust_ = trust;
  if (trust != Trust::kLost) trusted_s_ = now_;
  if (state.estimate_valid && is_finite(state.position)) history_.add(state.time_s, level_pose(state));
  dock_ = where_is_dock();
  if (place_ && sees_dock()) {
    from_place_.position = dock_.position - place_->position;
    from_place_.yaw = wrap_angle(dock_.yaw - place_->yaw);
  }
  if (near() && offset().x > config_.afar_m) {
    breaks_ = estimate_.breaks();
    rest_ = dock_.position;
  }
  remember_offset();
  if (near()) {
    watch_rest(dt);
    feel_push(dt);
  }
  const bool under_way = near() || phase_ == DockPhase::kApproach || phase_ == DockPhase::kSearch;
  if (const auto why = danger(); under_way && !why.empty() && !no_return()) back_off(why, wait_m_);
  switch (phase_) {
    case DockPhase::kApproach: step_approach(dt); break;
    case DockPhase::kSearch: step_search(dt); break;
    case DockPhase::kAlign: step_align(dt); break;
    case DockPhase::kAbove: step_above(dt); break;
    case DockPhase::kDown: step_down(dt); break;
    case DockPhase::kBackOff: step_back_off(dt); break;
    case DockPhase::kGaveUp:
      if (place_) keep_away(dt, config_.hold_m);
      break;
    case DockPhase::kDocked: break;
  }
  return {phase_, reference_, phase_ == DockPhase::kDocked};
}

}  // namespace buzz
