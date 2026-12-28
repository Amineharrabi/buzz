// The last metre home, flown in a small closed loop: a drone that lags and wobbles, a dock on somebody who sways, and markers that
// come late, noisy, or not at all. It shows that the logic is sound. It is no proof for the full simulator.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <random>
#include <string>
#include <vector>

#include "buzz/docking.hpp"

using namespace buzz;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.81;
constexpr double kDegree = kPi / 180.0;

Vec3 scaled(const Vec3& v, double f) { return {v.x * f, v.y * f, v.z * f}; }
Vec3 turned(const Vec3& v, double yaw) { return rotate(from_yaw(yaw), v); }

// What a trial is like. Lengths in metres, times in seconds.
struct Conditions {
  double sway{1.0};            // times 10 mm forwards and 6 mm sideways (RMS), 0.05 to 1 Hz, plus 3 mm of breathing
  double wobble{1.0};          // times that of the drone in still air: 3 mm in half of the time, 7 mm at 95%
  double push{0.0};            // towards the chest within 7 cm of the board, as a share of the weight
  double push_from{0.07};      // or within so much
  double found{0.95};          // share of the pictures in which a readable marker is found
  double wrong{0.01};          // and in which it is somewhere else
  double follows_person{0.0};  // share of the sway that the drone's own position wrongly takes part in
  double latest_s{0.10};       // delay of a marker pose, at most
  double corner_px{0.3};       // error of a marker's corner in the picture
  double every_s{0.1};         // time between two pictures
  double clock_s{0.0};         // the pictures were really taken this much earlier than they say
  double lag_s{0.5};           // of the drone behind a setpoint that moves
  double speed_gain{3.0};      // how quickly it reaches the speed it wants, 1/s
  bool markers{true};
  bool station{true};          // still talks after the start
  bool station_notices{true};  // that the operator walks
  // The operator starts to walk when the drone reaches this phase, a moment later.
  std::optional<DockPhase> walks_in{};
  double walks_after_s{0.0};
  double walks_towards{0.0};   // 0: the way the chest faces, so into the drone
  double walk_acceleration{1.0};
  double walk_ease{0.0};       // seconds until they speed up that much
  double walk_speed{1.0};
  double turns{0.0};           // rad/s, up to a quarter turn
  bool walks_all_the_time{false};
};

// Low-pass noise of a given size.
struct Noise {
  double memory_s;
  double value{0.0};
  double next(double dt, double size, std::mt19937_64& rng) {
    const double keep = std::exp(-dt / memory_s);
    value = keep * value + std::sqrt(1.0 - keep * keep) * size * std::normal_distribution<double>()(rng);
    return value;
  }
};

// Many slow waves. Half of the power lies below 0.33 Hz, the rest goes up to 1 Hz.
class Sway {
 public:
  Sway(double rms, std::mt19937_64& rng) {
    constexpr int kEach = 12;
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    for (int i = 0; i < 2 * kEach; ++i) {
      const double hz = i < kEach ? 0.05 + 0.28 * unit(rng) : 0.33 + 0.67 * unit(rng);
      waves_.push_back({rms * std::sqrt(1.0 / kEach), 2.0 * kPi * hz, 2.0 * kPi * unit(rng)});
    }
  }
  double at(double t) const {
    double sum = 0.0;
    for (const Wave& w : waves_) sum += w.size * std::sin(w.rate * t + w.phase);
    return sum;
  }

 private:
  struct Wave {
    double size, rate, phase;
  };
  std::vector<Wave> waves_;
};

struct Outcome {
  bool docked{false};         // the drone says so
  bool seated{false};         // and it is true
  bool gave_up{false};
  Vec3 entry{};               // where it was in the dock's frame when it reached the top of the guides, the last time
  double entry_m{INFINITY};   // its level error then
  double seconds{0.0};
  int tries{0};
  double clearance_m{INFINITY};  // least distance between the guards of the drone and the board
  double highest_m{-INFINITY};   // above the dock, while within half a metre of it
  double nearest_m{INFINITY};    // in front of the dock, before it is between the guides. Below 0 it is closer to the chest than the dock
  int guide_hits{0};             // it hit the guides from the side, or stood on them
  bool walking_at_docking{false};
  double leaving_s{0.0};         // from the first step of the operator until the drone moved away from the chest
  std::vector<DockPhase> phases{};
  std::vector<std::string> reasons{};
  bool was_in(DockPhase p) const { return std::find(phases.begin(), phases.end(), p) != phases.end(); }
  bool left_because(const std::string& why) const { return std::find(reasons.begin(), reasons.end(), why) != reasons.end(); }
};

class Simulation {
 public:
  static constexpr double kStep = 0.004, kUpdate = 0.02;
  static constexpr double kGuard = 0.05, kBoard = -0.11, kGuideTop = 0.025;  // of the drone, and in the dock's frame

  Conditions how;
  Docking docking;
  Vec3 position{}, velocity{};  // true
  double yaw{kPi};
  double time{0.0};
  VehicleState state{};
  Trust trust{Trust::kGood};
  DockCommand command{};
  Outcome out{};
  Vec3 estimate_jump{};         // added to the drone's own position
  std::function<void(Simulation&)> meddle{};

  Simulation(const Conditions& conditions, unsigned seed, const DockConfig& config = {})
      : how(conditions), docking(config), rng_(seed), sway_x_(0.010 * how.sway, rng_), sway_y_(0.006 * how.sway, rng_), breath_(2.0 * kPi * unit()) {
    yaw = kPi + normal(0.1);
    position = {1.2 + normal(0.05), normal(0.08), dock_position().z + 0.05 + normal(0.05)};
    turn_drift_ = normal(0.05);
    place_error_ = {normal(0.1), normal(0.1), normal(0.05)};
    place_turn_ = normal(0.08);
    lens_ = normal(0.005);
    tilt_ = {normal(0.3 * kDegree), normal(0.3 * kDegree)};
    if (how.walks_all_the_time) walk_start_ = 0.0;
    read_state();
    docking.start(place(), state);
  }

  Vec3 dock_position() const {
    return Vec3{sway_x_.at(time) + 0.003 * how.sway * std::sin(2.0 * kPi * 0.25 * time + breath_), sway_y_.at(time), 1.35} + walked_;
  }
  double dock_yaw() const { return walked_turn_; }
  DockFix dock() const { return {dock_position(), dock_yaw(), dock_velocity_, {}, 0.0}; }
  Vec3 offset() const { return to_dock(dock(), position); }
  bool walking() const { return walk_start_ >= 0.0 && time >= walk_start_; }
  double walked_s() const { return sat_s_ - walk_start_; }  // when it sat down on them
  double speed_when_sat() const { return sat_speed_; }

  void step() {
    const Vec3 before = dock_position();
    walk();
    time += kStep;
    dock_velocity_ = scaled(dock_position() - before, 1.0 / kStep);
    fly();
    touch();
    if (time >= next_update_ - 1e-9) {
      next_update_ += kUpdate;
      think();
    }
    watch();
  }

  Outcome run(double most_s = 120.0) {
    double ends = most_s;
    while (time < ends) {
      step();
      if (command.phase == DockPhase::kDocked && !out.docked) {
        out.docked = true;
        out.walking_at_docking = walking();
        sat_s_ = time;
        sat_speed_ = norm_xy(walk_velocity());
        out.seconds = time;
        ends = std::min(ends, time + 0.4);
      }
      if (command.phase == DockPhase::kGaveUp && !out.gave_up) {
        out.gave_up = true;
        out.seconds = time;
        ends = std::min(ends, time + 2.0);
      }
    }
    out.tries = docking.tries();
    out.seated = out.docked && seated_;
    return out;
  }

  // Without any docking: how far it is from the middle of its hover, and how late it follows a setpoint that moves away.
  std::vector<double> hover(double seconds) {
    command.reference = {state.position, {}, state.yaw};
    std::vector<Vec3> places;
    Vec3 middle{};
    for (int i = 0; i * kStep < seconds; ++i) {
      fly_free(i);
      if (i * kStep < 4.0) continue;
      places.push_back(position);
      middle = middle + position;
    }
    middle = scaled(middle, 1.0 / static_cast<double>(places.size()));
    std::vector<double> off;
    for (const Vec3& p : places) off.push_back(norm_xy(p - middle));
    return off;
  }
  double lag(double speed) {
    command.reference = {state.position, {speed, 0.0, 0.0}, state.yaw};
    for (int i = 0; i * kStep < 12.0; ++i) {
      command.reference.position.x += speed * kStep;
      fly_free(i);
    }
    return (command.reference.position.x - state.position.x) / speed;
  }

 private:
  void fly_free(int step) {
    time += kStep;
    fly();
    if (step % 5 == 0) read_state();
  }

  double unit() { return std::uniform_real_distribution<double>(0.0, 1.0)(rng_); }
  double normal(double size) { return size * std::normal_distribution<double>()(rng_); }

  Vec3 walk_velocity() const { return {pace_, 0.0, 0.0}; }  // only its size counts
  void walk() {
    if (!walking()) return;
    const double since = time - walk_start_, ease = how.walk_ease, eased = since < ease ? since * since / (2.0 * ease) : since - ease / 2.0;
    pace_ = std::min(how.walk_speed, how.walk_acceleration * eased);
    walked_ = walked_ + scaled(turned({std::cos(how.walks_towards), std::sin(how.walks_towards), 0.0}, walked_turn_), pace_ * kStep);
    if (std::abs(walked_turn_) < kPi / 2) walked_turn_ += how.turns * kStep;
  }

  // The cascade of PX4 with the gains of config/airframes, slowed down until it follows a moving setpoint 0.5 s late, as measured.
  void fly() {
    if (motors_off_ && !seated_) velocity = velocity + Vec3{0.0, 0.0, -kGravity * kStep};
    if (motors_off_ || seated_) {
      if (seated_) position = from_dock(dock(), seat_);
      else position = position + scaled(velocity, kStep);
      return;
    }
    constexpr double kGain = 1.5, kClimbGain = 2.0, kClimbSpeedGain = 6.0, kTilting = 0.1, kSpinning = 0.03;
    const Reference& want = command.reference;
    const Vec3 gap = want.position - state.position;
    Vec3 speed{kGain * gap.x + (1.0 - how.lag_s * kGain) * want.velocity.x, kGain * gap.y + (1.0 - how.lag_s * kGain) * want.velocity.y, kClimbGain * gap.z};
    const double level = norm_xy(speed), most = 1.5;
    if (level > most) speed = {speed.x * most / level, speed.y * most / level, speed.z};
    speed.z = std::clamp(speed.z, -0.7, 0.7);
    const Vec3 slip = speed - state.velocity;
    Vec3 push{how.speed_gain * slip.x, how.speed_gain * slip.y, std::clamp(kClimbSpeedGain * slip.z, -4.0, 4.0)};
    if (const double hard = norm_xy(push); hard > 4.0) push = {push.x * 4.0 / hard, push.y * 4.0 / hard, push.z};
    const Vec3 late = turned(push, -turn_drift_) - thrust_;
    thrust_ = thrust_ + Vec3{late.x * kStep / kTilting, late.y * kStep / kTilting, late.z * kStep / kSpinning};
    constexpr double kGusts = 0.018;  // m/s^2, gives the wobble measured in still air
    Vec3 other{gust_[0].next(kStep, kGusts * how.wobble, rng_), gust_[1].next(kStep, kGusts * how.wobble, rng_), gust_[2].next(kStep, 1.5 * kGusts * how.wobble, rng_)};
    if (offset().x - kGuard - kBoard < how.push_from) other = other + turned({-how.push * kGravity, 0.0, 0.0}, dock_yaw());
    velocity = velocity + scaled(thrust_ + other, kStep);
    position = position + scaled(velocity, kStep);
    yaw = wrap_angle(yaw + std::clamp(wrap_angle(want.yaw - turn_drift_ - yaw), -1.0, 1.0) * kStep / 0.2);
  }

  // The board, the guides around the ledge, and its seat.
  void touch() {
    if (seated_) return;
    const DockFix d = dock();
    Vec3 at = to_dock(d, position);
    const Vec3 before = at;
    const bool beside_board = std::abs(at.y) < 0.12 && at.z < 0.175 && at.z > -0.1;
    if (beside_board) out.clearance_m = std::min(out.clearance_m, at.x - kGuard - kBoard);
    if (beside_board && at.x - kGuard < kBoard) at.x = kBoard + kGuard;
    const bool above_ledge = std::abs(at.y) < 0.12 && at.x < 0.12;
    const double room = 0.003 + 0.025 * std::clamp(at.z / kGuideTop, 0.0, 1.0);
    if (at.z >= kGuideTop) in_guides_ = false;
    if (above_ledge && at.z < kGuideTop && !in_guides_) {
      in_guides_ = std::abs(at.y) < 0.028 && at.x < 0.028 && last_z_ >= kGuideTop;
      if (in_guides_) {
        out.entry = at;
        out.entry_m = norm_xy(at);
      } else {
        ++out.guide_hits;
        at.z = kGuideTop;
      }
    }
    if (in_guides_) {
      if (at.x > room + 0.005 && command.phase == DockPhase::kBackOff) ++out.guide_hits;
      at.y = std::clamp(at.y, -room, room);
      at.x = std::min(at.x, room);
      if (at.z <= 0.0) {
        at.z = 0.0;
        seat_ = at;
        seated_ = norm_xy(at) < 0.025;
      }
    }
    last_z_ = at.z;
    if (norm(at - before) > 0.0) {
      position = from_dock(d, at);
      velocity = {dock_velocity_.x, dock_velocity_.y, std::max(velocity.z, 0.0)};
    }
  }

  void read_state() {
    const Vec3 dock_moves = dock_position() - Vec3{0.0, 0.0, 1.35};
    // 26 mm per square root of a metre flown, as measured, and very little on the spot. It goes on the same way for about a second.
    const double wander = (0.0007 + 0.026 * std::sqrt(std::max(0.0, norm(velocity) - 0.03))) / std::sqrt(2.0);
    const Vec3 drift{drift_[0].next(kUpdate, wander, rng_), drift_[1].next(kUpdate, wander, rng_), drift_[2].next(kUpdate, 0.6 * wander, rng_)};
    slid_ = slid_ + scaled(drift, kUpdate);
    const Vec3 believed = turned(position, turn_drift_) + slid_ - scaled(dock_moves, how.follows_person) + estimate_jump;
    state.velocity = turned(velocity, turn_drift_) - scaled(dock_velocity_, how.follows_person) + drift + Vec3{normal(0.01), normal(0.01), normal(0.01)};
    state.position = believed + Vec3{normal(0.0007), normal(0.0007), normal(0.0007)};
    state.yaw = wrap_angle(yaw + turn_drift_);
    state.time_s = time;
    state.estimate_valid = state.armed = state.offboard = true;
    state.landed = seated_;
  }

  // The dock as the station believes it: a little off, and it notices the first step late.
  DockPlace place() const {
    DockPlace p;
    p.time_s = time;
    p.position = state.position + turned(dock_position() - position, turn_drift_) + place_error_;
    p.yaw = wrap_angle(dock_yaw() + turn_drift_ + place_turn_);
    p.standing = !walking() || !how.station_notices;
    p.velocity = p.standing ? Vec3{} : turned(dock_velocity_, turn_drift_);
    p.sigma_m = 0.15;
    return p;
  }

  // Two cameras, 2.5 cm to the left and right of the nose. Above the ledge each sees only the small marker on its own side.
  void take_picture() {
    constexpr double kFocal = 343.0;
    const double level = yaw, delay = 0.06 + (how.latest_s - 0.06) * unit();
    const double pitch = thrust_.x * std::cos(level) + thrust_.y * std::sin(level);
    for (const Vec3& camera : {Vec3{0.05, 0.025, 0.0}, Vec3{0.05, -0.025, 0.0}}) {
      for (const DockMarker& m : DockEstimateConfig{}.markers) {
        const Vec3 ray = turned(from_dock(dock(), m.place) - position, -level) - camera;
        if (ray.x < 0.01 || !fits(ray, m.side_m, wrap_angle(dock_yaw() + kPi - level), pitch / kGravity)) continue;
        if (!how.markers || unit() > how.found) continue;
        const double far = norm(ray);
        const double along = normal(how.corner_px * far * far / (kFocal * m.side_m)) + lens_ * far, across = how.corner_px * far / (2.0 * kFocal);
        Vec3 seen = scaled(ray, 1.0 + along / far) + Vec3{0.0, normal(across), normal(across)};
        seen = seen + Vec3{0.0, seen.x * (tilt_[0] + normal(0.002)), seen.x * (tilt_[1] + normal(0.002))} + camera;
        if (unit() < how.wrong) seen = seen + Vec3{normal(0.2), normal(0.2), normal(0.2)};
        // The attitude is worth nothing on purpose: the drone must not need it.
        under_way_.push_back({time + delay, {time + how.clock_s, m.id, seen, from_yaw(normal(0.6))}});
      }
    }
  }

  static bool fits(const Vec3& ray, double side, double turn, double pitch) {
    constexpr double kFocal = 343.0, kReadable = 25.0;
    if (kFocal * side / ray.x < kReadable) return false;
    for (const double a : {-0.5, 0.5}) {
      for (const double b : {-0.5, 0.5}) {
        const Vec3 corner = ray + Vec3{side * a * std::sin(turn), side * a * std::cos(turn), side * b};
        if (corner.x < 0.01 || std::abs(corner.y / corner.x) * kFocal > 320.0 || std::abs(corner.z / corner.x + pitch) * kFocal > 200.0) return false;
      }
    }
    return true;
  }

  void think() {
    read_state();
    if (meddle) meddle(*this);
    if (how.station && time >= next_place_) {
      next_place_ = time + 0.5;
      places_.push_back({time + 0.3, place()});
    }
    while (!places_.empty() && places_.front().first <= time) {
      docking.update_place(places_.front().second);
      places_.erase(places_.begin());
    }
    if (time >= next_picture_) {
      next_picture_ += how.every_s;
      take_picture();
    }
    for (std::size_t i = 0; i < under_way_.size();) {
      if (under_way_[i].first > time) {
        ++i;
        continue;
      }
      docking.see(under_way_[i].second, state);
      under_way_.erase(under_way_.begin() + static_cast<std::ptrdiff_t>(i));
    }
    command = docking.update(state, trust);
    if (command.request_land && motors_stop_ < 0.0) motors_stop_ = time + 0.05;
    if (motors_stop_ >= 0.0 && time >= motors_stop_) motors_off_ = true;
    if (out.phases.empty() || out.phases.back() != command.phase) {
      out.phases.push_back(command.phase);
      if (command.phase == DockPhase::kBackOff) out.reasons.emplace_back(docking.reason());
    }
    if (how.walks_in && walk_start_ < 0.0 && command.phase == *how.walks_in) walk_start_ = time + how.walks_after_s;
  }

  void watch() {
    const Vec3 at = offset();
    if (norm_xy(at) < 0.5) out.highest_m = std::max(out.highest_m, at.z);
    if (!in_guides_ && !seated_ && !out.docked) out.nearest_m = std::min(out.nearest_m, at.x);
    if (walking() && out.leaving_s == 0.0 && command.phase == DockPhase::kBackOff) out.leaving_s = time - walk_start_;
  }

  std::mt19937_64 rng_;
  Sway sway_x_, sway_y_;
  double breath_;
  std::array<Noise, 3> gust_{Noise{0.3}, Noise{0.3}, Noise{0.3}};
  std::array<Noise, 3> drift_{Noise{1.0}, Noise{1.0}, Noise{1.0}};
  Vec3 thrust_{}, slid_{}, dock_velocity_{}, walked_{}, place_error_{}, seat_{};
  double turn_drift_{0.0}, place_turn_{0.0}, lens_{0.0}, walked_turn_{0.0}, last_z_{1.0};
  std::array<double, 2> tilt_{};
  double pace_{0.0}, sat_s_{0.0}, sat_speed_{0.0}, walk_start_{-1.0}, next_update_{0.0}, next_picture_{0.0}, next_place_{0.0}, motors_stop_{-1.0};
  bool in_guides_{false}, seated_{false}, motors_off_{false};
  std::vector<std::pair<double, MarkerSeen>> under_way_;
  std::vector<std::pair<double, DockPlace>> places_;
};

double share_below(std::vector<double> values, double share) {
  if (values.empty()) return NAN;
  std::sort(values.begin(), values.end());
  return values[static_cast<std::size_t>(share * static_cast<double>(values.size() - 1))];
}

struct Summary {
  int trials{0}, docked{0}, seated{0}, within{0}, gave_up{0}, touched_board{0}, guide_hits{0}, first_try{0}, walking_at_docking{0};
  double tries{0.0}, highest_m{-INFINITY};
  std::vector<double> errors{}, seconds{}, clearances{}, nearest{}, leaving{};

  void add(const Outcome& o) {
    ++trials;
    docked += o.docked;
    seated += o.seated;
    within += o.docked && o.entry_m < 0.02;
    gave_up += o.gave_up;
    touched_board += o.clearance_m <= 0.0;
    guide_hits += o.guide_hits > 0;
    first_try += o.docked && o.tries == 1;
    walking_at_docking += o.docked && o.walking_at_docking;
    tries += o.tries;
    highest_m = std::max(highest_m, o.highest_m);
    if (o.docked) {
      errors.push_back(o.entry_m);
      seconds.push_back(o.seconds);
    }
    if (std::isfinite(o.clearance_m)) clearances.push_back(o.clearance_m);
    nearest.push_back(o.nearest_m);
    if (o.leaving_s > 0.0) leaving.push_back(o.leaving_s);
  }
  double part(int count) const { return static_cast<double>(count) / trials; }
  void print(const char* name) const {
    const auto mm = [](const std::vector<double>& values, double share) { return 1000.0 * share_below(values, share); };
    std::printf("%-26s n=%d within 2 cm %5.1f%% seated %5.1f%% gave up %4.1f%% first try %5.1f%% each try %5.1f%% | ", name, trials, 100 * part(within),
                100 * part(seated), 100 * part(gave_up), 100 * part(first_try), 100 * within / std::max(1.0, tries));
    std::printf("error median %4.1f mm, 95%% %4.1f mm | tries %.2f | time median %4.1f s, 95%% %4.1f s | ", mm(errors, 0.5), mm(errors, 0.95), tries / trials,
                share_below(seconds, 0.5), share_below(seconds, 0.95));
    std::printf("nearest median %5.1f mm, 5%% %5.1f mm, worst %5.1f mm | board touched %d, guides hit %d\n", mm(nearest, 0.5), mm(nearest, 0.05), mm(nearest, 0.0),
                touched_board, guide_hits);
  }
};

Summary fly_many(const Conditions& how, int trials, const char* name, const DockConfig& config = {}) {
  Summary sum;
  for (int seed = 1; seed <= trials; ++seed) sum.add(Simulation(how, static_cast<unsigned>(seed), config).run());
  sum.print(name);
  return sum;
}

// The simplest drone there is: it follows its setpoint with a first-order lag, in front of a dock that stands still, with perfect pictures.
struct Follower {
  DockFix dock{{3.0, -2.0, 1.3}, 0.7, {}, {}, 0.0};
  Docking docking{};
  VehicleState state{};
  DockCommand command{};
  double floor_m{0.0};  // it cannot get lower than this over the dock
  bool markers{true};
  int steps{0};

  Follower() {
    state.position = from_dock(dock, {1.2, 0.05, 0.08});
    state.yaw = wrap_angle(dock.yaw + kPi);
    state.estimate_valid = state.armed = state.offboard = true;
    state.landed = false;
    start();
  }
  void start() {
    DockPlace place;
    place.time_s = state.time_s;
    place.position = dock.position + Vec3{0.08, -0.05, 0.02};
    place.yaw = dock.yaw + 0.1;
    place.standing = true;
    docking.start(place, state);
    command = docking.update(state, Trust::kGood);
  }
  Vec3 offset() const { return to_dock(dock, state.position); }

  void step() {
    constexpr double kDt = 0.02, kFollows = 4.0;
    const Vec3 before = state.position;
    Vec3 at = to_dock(dock, before + scaled(command.reference.position - before, kFollows * kDt));
    at.z = std::max(at.z, floor_m);
    state.position = from_dock(dock, at);
    state.velocity = scaled(state.position - before, 1.0 / kDt);
    state.yaw = wrap_angle(state.yaw + wrap_angle(command.reference.yaw - state.yaw) * kFollows * kDt);
    state.time_s += kDt;
    if (++steps % 5 == 0 && markers) look();
    command = docking.update(state, Trust::kGood);
  }
  void look() {
    for (const DockMarker& m : DockEstimateConfig{}.markers) {
      const Vec3 seen = turned(from_dock(dock, m.place) - state.position, -state.yaw);
      const double pixels = 343.0 * m.side_m / (seen.x - 0.05);
      if (pixels > 25.0) docking.see({state.time_s, m.id, seen, {}}, state);
    }
  }
  bool fly_until(DockPhase phase, double most_s = 60.0) {
    for (const double ends = state.time_s + most_s; state.time_s < ends;) {
      step();
      if (command.phase == phase) return true;
    }
    return false;
  }
};

// For the estimate alone.
const DockFix kDock{{3.0, -2.0, 1.3}, 0.7, {}, {}, 0.0};

Pose eye_at(const DockFix& dock, const Vec3& place) { return {from_dock(dock, place), from_yaw(dock.yaw + kPi)}; }

MarkerSeen seen(const DockFix& dock, const Pose& eye, int id, double time_s) {
  const DockEstimateConfig config;
  return {time_s, id, turned(from_dock(dock, config.markers.at(static_cast<std::size_t>(id)).place) - eye.position, -yaw_of(eye.attitude)), {}};
}

// Sees the large marker from half a metre, ten times a second. Returns the time of the last picture.
double watch(DockEstimate& estimate, const DockFix& dock, double from_s, int pictures) {
  double time = from_s;
  for (int i = 0; i < pictures; ++i) {
    time = from_s + 0.1 * i;
    const Pose eye = eye_at(dock, {0.5, 0.02, 0.05});
    estimate.see(seen(dock, eye, 0, time), eye);
  }
  return time;
}

// Swings it from side to side over the dock while it believes that it stands still. How far beside the dock it is when it has come down to the guides,
// 0.2 s after it decided to, or nothing if it never does.
std::optional<double> comes_down_swinging(Follower& f, double swing_m, double starts_at) {
  constexpr double kDt = 0.02, kTurns = 6.0, kGuidesS = 0.2;  // rad/s, about one swing a second
  const DockConfig config;
  const auto side = [&](double t) { return swing_m * std::sin(starts_at + kTurns * t); };
  for (int i = 1; i * kDt < 5.0; ++i) {
    f.state.position = from_dock(f.dock, {config.aim_out_m, side(i * kDt), config.above_m});
    f.state.velocity = {};
    f.state.time_s += kDt;
    if (i % 5 == 0) f.look();
    f.command = f.docking.update(f.state, Trust::kGood);
    if (f.command.phase == DockPhase::kDown) return std::abs(side(i * kDt + kGuidesS));
  }
  return std::nullopt;
}

}  // namespace

TEST(DockEstimate, FindsTheDockAndItsHeading) {
  DockEstimate estimate;
  estimate.restart(kDock.yaw - 0.1);
  const Pose eye = eye_at(kDock, {0.12, 0.01, 0.05});
  for (int i = 0; i < 30; ++i) {
    EXPECT_EQ(estimate.found(), i >= 4);
    for (const int id : {0, 1, 2}) EXPECT_TRUE(estimate.see(seen(kDock, eye, id, 0.1 * i), eye));
  }
  const DockFix fix = estimate.at(2.9);
  EXPECT_LT(norm(fix.position - kDock.position), 0.002);
  EXPECT_NEAR(fix.yaw, kDock.yaw, 0.02);
  EXPECT_LT(norm(fix.velocity), 0.01);
  EXPECT_LT(estimate.sigma_m(), DockConfig{}.go_sigma_m);
}

TEST(DockEstimate, DoesNotUseTheAttitudeOfAMarker) {
  DockEstimate plain, confused;
  plain.restart(kDock.yaw);
  confused.restart(kDock.yaw);
  const Pose eye = eye_at(kDock, {0.8, 0.0, 0.05});
  for (int i = 0; i < 10; ++i) {
    MarkerSeen marker = seen(kDock, eye, 0, 0.1 * i);
    plain.see(marker, eye);
    marker.attitude = from_yaw(0.5 * i);
    confused.see(marker, eye);
  }
  EXPECT_DOUBLE_EQ(plain.at(1.0).position.y, confused.at(1.0).position.y);
  EXPECT_DOUBLE_EQ(plain.at(1.0).yaw, confused.at(1.0).yaw);
}

TEST(DockEstimate, TwoCamerasAtOneMomentCountOnce) {
  DockEstimate estimate;
  estimate.restart(kDock.yaw);
  const Pose eye = eye_at(kDock, {0.5, 0.0, 0.05});
  for (int i = 0; i < 8; ++i) estimate.see(seen(kDock, eye, 0, 0.0), eye);
  EXPECT_FALSE(estimate.found());
  const double now = watch(estimate, kDock, 0.1, 10);
  ASSERT_TRUE(estimate.found());
  MarkerSeen wrong = seen(kDock, eye, 0, now + 0.1);
  wrong.position.y += 0.3;
  for (int i = 0; i < 8; ++i) EXPECT_FALSE(estimate.see(wrong, eye));
  EXPECT_EQ(estimate.breaks(), 0);
}

TEST(DockEstimate, DoesNotBelieveWrongMarkers) {
  DockEstimate estimate;
  estimate.restart(kDock.yaw);
  double now = watch(estimate, kDock, 0.0, 10);
  const Pose eye = eye_at(kDock, {0.5, 0.02, 0.05});
  for (const Vec3& off : {Vec3{0.0, 0.3, 0.0}, Vec3{0.2, -0.2, 0.1}, Vec3{-0.1, 0.0, -0.3}}) {  // several in a row, each somewhere else
    MarkerSeen wrong = seen(kDock, eye, 0, now += 0.1);
    wrong.position = wrong.position + off;
    EXPECT_FALSE(estimate.see(wrong, eye));
  }
  EXPECT_EQ(estimate.breaks(), 0);
  EXPECT_LT(norm(estimate.at(now).position - kDock.position), 0.005);
  MarkerSeen marker = seen(kDock, eye, 0, now + 0.1);
  marker.id = 17;
  EXPECT_FALSE(estimate.see(marker, eye));  // not on the board
  marker = seen(kDock, eye, 0, now + 0.1);
  marker.position.z = NAN;
  EXPECT_FALSE(estimate.see(marker, eye));
  EXPECT_FALSE(estimate.see(seen(kDock, eye, 0, 0.3), eye));  // older than what it knows
  EXPECT_TRUE(estimate.see(seen(kDock, eye, 0, now + 0.1), eye));
}

// With weak vision in front of the chest, the drone's own position slides away by 1 to 2 cm in half a second. To it, that looks like the dock.
TEST(DockEstimate, FollowsWhenTheDronesOwnPositionSlides) {
  DockEstimate estimate;
  estimate.restart(kDock.yaw);
  double now = watch(estimate, kDock, 0.0, 10);
  DockFix slid = kDock;
  for (int i = 1; i <= 5; ++i) {
    slid.position = from_dock(kDock, {0.0, 0.006 * i, 0.0});
    now = watch(estimate, slid, now + 0.1, 1);
  }
  slid.position = from_dock(kDock, {0.02, 0.03, 0.0});  // and a jump of 2 cm when vision comes back
  now = watch(estimate, slid, now + 0.1, 3);
  EXPECT_EQ(estimate.breaks(), 0);
  EXPECT_TRUE(estimate.found());
  EXPECT_LT(norm(estimate.at(now).position - slid.position), 0.008);
}

TEST(DockEstimate, NoticesThatTheDockIsElsewhere) {
  DockEstimate estimate;
  estimate.restart(kDock.yaw);
  double now = watch(estimate, kDock, 0.0, 10);
  DockFix moved = kDock;
  moved.position = from_dock(kDock, {0.0, 0.25, 0.0});
  now = watch(estimate, moved, now + 0.1, DockEstimateConfig{}.max_refused);
  EXPECT_EQ(estimate.breaks(), 1);
  EXPECT_FALSE(estimate.found());
  now = watch(estimate, moved, now + 0.1, 10);
  EXPECT_TRUE(estimate.found());
  EXPECT_LT(norm(estimate.at(now).position - moved.position), 0.01);
}

TEST(DockEstimate, StaysWithTheDroneWhenItsPositionJumps) {
  DockEstimate estimate;
  estimate.restart(kDock.yaw);
  const double now = watch(estimate, kDock, 0.0, 10);
  const Pose from = eye_at(kDock, {0.5, 0.02, 0.05}), to{from.position + Vec3{0.4, -0.3, 0.1}, from_yaw(yaw_of(from.attitude) + 0.2)};
  const Vec3 before = turned(estimate.at(now).position - from.position, -yaw_of(from.attitude));
  estimate.carry(from, to);
  EXPECT_LT(norm(turned(estimate.at(now).position - to.position, -yaw_of(to.attitude)) - before), 1e-9);
}

// What the numbers of the other tests rest on.
TEST(DockSimulation, DroneAndOperatorMoveAsMeasured) {
  std::vector<double> off;
  double sway = 0.0;
  int times = 0;
  for (unsigned seed = 1; seed <= 20; ++seed) {
    for (const double o : Simulation({}, seed).hover(20.0)) off.push_back(o);
    std::mt19937_64 rng(seed);
    const Sway forwards(0.010, rng);
    for (double t = 0.0; t < 60.0; t += 0.1, ++times) sway += forwards.at(t) * forwards.at(t);
  }
  EXPECT_NEAR(share_below(off, 0.5), 0.003, 0.001);
  EXPECT_NEAR(share_below(off, 0.95), 0.007, 0.002);
  EXPECT_NEAR(std::sqrt(sway / times), 0.010, 0.001);
  Conditions calm;
  calm.wobble = 0.0;
  EXPECT_NEAR(Simulation(calm, 1).lag(0.2), 0.5, 0.05);
}

TEST(Docking, DoesNothingBeforeItIsStarted) {
  Docking docking;
  VehicleState state;
  state.position = {1.0, 2.0, 3.0};
  const DockCommand command = docking.update(state, Trust::kGood);
  EXPECT_EQ(command.phase, DockPhase::kGaveUp);
  EXPECT_FALSE(command.request_land);
  EXPECT_LT(norm(command.reference.position - state.position), 1e-9);
}

TEST(Docking, SeatsInTheFirstTryOnADockThatStandsStill) {
  Follower drone;
  double nearest = INFINITY, highest = -INFINITY;
  while (drone.state.time_s < 60.0 && drone.command.phase != DockPhase::kDocked) {
    drone.step();
    const Vec3 setpoint = to_dock(drone.dock, drone.command.reference.position);
    nearest = std::min(nearest, setpoint.x);
    if (setpoint.x < 0.5) highest = std::max(highest, setpoint.z);
  }
  EXPECT_EQ(drone.command.phase, DockPhase::kDocked) << drone.docking.reason();
  EXPECT_TRUE(drone.command.request_land);
  EXPECT_EQ(drone.docking.tries(), 1) << drone.docking.reason();
  EXPECT_LT(norm_xy(drone.offset()), 0.012);
  EXPECT_LT(drone.state.time_s, 25.0);
  EXPECT_GT(nearest, -0.005);  // the setpoint never closer to the body than the dock
  EXPECT_LT(highest, 0.08);    // and well below the top of the board
}

// A picture that is 0.1 s old shows where the dock was then, and the drone has moved 3 cm since.
TEST(Docking, PlacesAPictureWhereItWasTaken) {
  Docking docking;
  VehicleState state;
  const auto fly = [&](double t) {
    state.time_s = t;
    state.position = from_dock(kDock, {1.0, -0.3 + 0.3 * t, 0.05});
    state.velocity = turned({0.0, 0.3, 0.0}, kDock.yaw);
    state.yaw = wrap_angle(kDock.yaw + kPi);
    state.estimate_valid = true;
  };
  fly(0.0);
  docking.start({0.0, kDock.position, kDock.yaw, {}, 0.1, true}, state);
  for (int i = 1; i <= 100; ++i) {
    fly(0.02 * i);
    if (i > 5 && i % 5 == 0) {
      const VehicleState now = state;
      fly(now.time_s - 0.1);
      const MarkerSeen marker = seen(kDock, {state.position, from_yaw(state.yaw)}, 0, state.time_s);
      state = now;
      docking.see(marker, state);
    }
    docking.update(state, Trust::kGood);
  }
  ASSERT_TRUE(docking.sees_dock());
  EXPECT_LT(norm(docking.offset() - to_dock(kDock, state.position)), 0.004);
}

TEST(Docking, SeatsOnSomebodyWhoStands) {
  const Summary sum = fly_many({}, 200, "normal");
  EXPECT_GE(sum.part(sum.within), 0.9);
  EXPECT_GE(sum.part(sum.seated), 0.9);
  EXPECT_GE(sum.part(sum.first_try), 0.75);
  EXPECT_EQ(sum.touched_board, 0);
  EXPECT_LT(sum.highest_m, 0.12);
}

// In the full simulator it swung at 6 to 14 cm/s in the worst landings and believed it was 2 to 3.
TEST(Docking, ComesDownWhereItSwingsTo) {
  DockConfig looking, trusting;
  looking.most_lean_m = looking.most_lean_in_m = 0.0;  // a drone that is moved and feels no speed thinks that something pushes it
  trusting = looking;                                  // looks only at where it is
  trusting.swing_lately = trusting.swing_before = trusting.swing_to_setpoint = 0.0;
  double worst = 0.0, mean = 0.0, mean_trusting = 0.0;
  constexpr int kStarts = 12;
  for (int i = 0; i < kStarts; ++i) {
    for (const bool looks_ahead : {true, false}) {
      Follower f;
      f.docking = Docking(looks_ahead ? looking : trusting);
      f.start();
      ASSERT_TRUE(f.fly_until(DockPhase::kAbove));
      const auto beside = comes_down_swinging(f, 0.017, 2.0 * kPi * i / kStarts);
      ASSERT_TRUE(beside.has_value());
      (looks_ahead ? mean : mean_trusting) += *beside / kStarts;
      if (looks_ahead) worst = std::max(worst, *beside);
    }
  }
  EXPECT_LT(worst, 0.012);
  EXPECT_LT(mean, 0.006);
  EXPECT_GT(mean_trusting, 0.010);
}

// Most of them are worse than what was measured, so the shares may be lower. The board stays out of reach all the same.
TEST(Docking, KeepsAwayFromTheBodyInWorseConditions) {
  struct Case {
    const char* name;
    double least;
    std::function<void(Conditions&)> change;
  };
  const auto rough = [](Conditions& c) {  // the drone of the fast simulation: 7 mm of wobble in each direction, and it gets to its speed in 0.25 s
    c.wobble = 3.0;
    c.speed_gain = 4.0;
  };
  const std::vector<Case> cases{
      {"sway 0.5", 0.9, [](Conditions& c) { c.sway = 0.5; }},
      {"sway 1.6", 0.7, [](Conditions& c) { c.sway = 1.6; }},
      {"wobble 2", 0.85, [](Conditions& c) { c.wobble = 2.0; }},
      {"wobble 3", 0.85, [](Conditions& c) { c.wobble = 3.0; }},
      {"push 0.01", 0.85, [](Conditions& c) { c.push = 0.01; }},
      {"push 0.02", 0.8, [](Conditions& c) { c.push = 0.02; }},
      {"push 0.03", 0.85, [](Conditions& c) { c.push = 0.03; }},
      {"push 0.05", 0.8, [](Conditions& c) { c.push = 0.05; }},
      {"dim, 76% found", 0.85, [](Conditions& c) { c.found = 0.76; }},
      {"position follows person", 0.85, [](Conditions& c) { c.follows_person = 0.7; }},
      {"rough", 0.9, rough},
      {"rough, no lag", 0.9, [&](Conditions& c) { rough(c); c.lag_s = 0.0; }},
      {"rough, 5 pictures a second", 0.85, [&](Conditions& c) { rough(c); c.every_s = 0.2; }},
      {"rough, clocks 30 ms apart", 0.85, [&](Conditions& c) { rough(c); c.clock_s = 0.03; }},
      {"station silent", 0.85, [](Conditions& c) { c.station = false; }},
  };
  for (const Case& each : cases) {
    Conditions how;
    each.change(how);
    const Summary sum = fly_many(how, 30, each.name);
    EXPECT_GE(sum.part(sum.within), each.least) << each.name;
    // With the strongest push of air that we assume, one of 30 touches the board. Turning away earlier than now would end too many good approaches.
    EXPECT_LE(sum.touched_board, std::string(each.name) == "push 0.05" ? 1 : 0) << each.name;
    EXPECT_LT(sum.highest_m, 0.15) << each.name;
  }
}

TEST(Docking, NeverDocksOnSomebodyWhoWalks) {
  for (const bool station_notices : {true, false}) {
    for (const double speed : {0.3, 0.6, 1.0}) {
      for (int way = 0; way < 4; ++way) {
        Conditions how;
        how.walks_all_the_time = true;
        how.station_notices = station_notices;
        how.walk_speed = speed;
        how.walks_towards = way * kPi / 2.0;
        const Outcome out = Simulation(how, static_cast<unsigned>(way + 1)).run();
        EXPECT_FALSE(out.docked) << "speed " << speed << " way " << way << " station notices " << station_notices;
        EXPECT_TRUE(out.gave_up) << "speed " << speed << " way " << way << " station notices " << station_notices;
      }
    }
  }
}

// It needs a moment to notice. A decision to go down that falls into this moment is carried out, because the dock has hardly moved yet.
// Somebody who walks towards the drone gets to it before it can do anything, so only then may it touch the board.
TEST(Docking, LeavesWhenTheOperatorStartsToWalk) {
  int above = 0, docked_from_above = 0;
  for (const DockPhase phase : {DockPhase::kApproach, DockPhase::kSearch, DockPhase::kAlign, DockPhase::kAbove, DockPhase::kDown}) {
    for (int way = 0; way < 5; ++way) {  // forwards, left, back, right, turning on the spot
      for (unsigned seed = 1; seed <= 5; ++seed) {
        Conditions how;
        how.walks_in = phase;
        how.walks_after_s = phase == DockPhase::kAlign ? 0.8 * seed : phase == DockPhase::kDown ? 0.02 * seed : 0.05 * seed;
        how.walks_towards = way * kPi / 2.0;
        if (way == 4) {
          how.walk_speed = 0.0;
          how.turns = 1.5;
        }
        const Outcome out = Simulation(how, seed).run(60.0);
        const auto where = std::string(to_string(phase)) + " way " + std::to_string(way) + " seed " + std::to_string(seed);
        if (phase == DockPhase::kAbove) {
          ++above;
          docked_from_above += out.walking_at_docking;
        } else if (phase != DockPhase::kDown) {
          EXPECT_FALSE(out.walking_at_docking) << where;
        }
        EXPECT_LT(out.leaving_s, 1.0) << where;
        EXPECT_LT(out.highest_m, 0.175) << where;  // never higher than the board, so never in front of the face
        EXPECT_TRUE(way == 0 || out.clearance_m > 0.0) << where;
      }
    }
  }
  EXPECT_LE(docked_from_above, above / 4);
}

TEST(Docking, GivesUpAtADistanceWithoutMarkers) {
  Conditions how;
  how.markers = false;
  for (unsigned seed = 1; seed <= 10; ++seed) {
    const Outcome out = Simulation(how, seed).run();
    EXPECT_TRUE(out.gave_up);
    EXPECT_FALSE(out.docked);
    EXPECT_EQ(out.tries, 3);
    EXPECT_GT(out.nearest_m, 0.4);
  }
}

TEST(Docking, CanBeStartedAgainAfterItGaveUp) {
  Follower drone;
  drone.markers = false;
  ASSERT_TRUE(drone.fly_until(DockPhase::kGaveUp, 120.0));
  EXPECT_GT(drone.offset().x, 0.4);
  drone.markers = true;
  drone.start();
  EXPECT_TRUE(drone.fly_until(DockPhase::kDocked)) << drone.docking.reason();
}

TEST(Docking, DocksWhenTheMarkersComeBackLate) {
  int docked = 0;
  for (unsigned seed = 1; seed <= 20; ++seed) {
    Simulation flight({}, seed);
    flight.meddle = [](Simulation& s) { s.how.markers = s.time > 7.0; };
    docked += flight.run().docked;
  }
  EXPECT_GE(docked, 18);
}

TEST(Docking, LeavesWhenTheMarkersAreGone) {
  int docked = 0;
  for (unsigned seed = 1; seed <= 20; ++seed) {
    Simulation flight({}, seed);
    double gone_since = -1.0;
    flight.meddle = [&gone_since](Simulation& s) {
      if (gone_since < 0.0 && s.offset().x < 0.25) gone_since = s.time;
      s.how.markers = gone_since < 0.0 || s.time > gone_since + 3.0;
      if (gone_since >= 0.0 && s.time > gone_since + 2.5 && s.time < gone_since + 2.6) {
        EXPECT_GT(s.offset().x, 0.4);
      }
    };
    const Outcome out = flight.run();
    EXPECT_TRUE(out.left_because("no marker in sight"));
    docked += out.docked;
  }
  EXPECT_GE(docked, 18);
}

// In the full simulator vision was gone for a moment in every second approach, right in front of the chest, and each time the drone flew away again.
TEST(Docking, AShortGapInVisionDoesNotSendItAway) {
  int first = 0;
  for (unsigned seed = 1; seed <= 20; ++seed) {
    Simulation flight({}, seed);
    double lost_since = -1.0;
    flight.meddle = [&](Simulation& s) {
      if (lost_since < 0.0 && s.offset().x < 0.1) lost_since = s.time;
      s.trust = lost_since >= 0.0 && s.time < lost_since + 0.5 ? Trust::kLost : Trust::kGood;
    };
    const Outcome out = flight.run();
    EXPECT_FALSE(out.left_because("position lost"));
    first += out.docked && out.tries == 1;
  }
  EXPECT_GE(first, 16);
}

TEST(Docking, LeavesWhenThePositionIsLost) {
  for (const bool invalid : {false, true}) {
    for (unsigned seed = 1; seed <= 5; ++seed) {
      Simulation flight({}, seed);
      double lost_since = -1.0, out_then = 0.0;
      flight.meddle = [&](Simulation& s) {
        if (lost_since < 0.0 && s.offset().x < 0.2) {
          lost_since = s.time;
          out_then = s.offset().x;
        }
        const bool lost = lost_since >= 0.0 && s.time < lost_since + 2.2;
        s.trust = lost && !invalid ? Trust::kLost : Trust::kGood;
        if (lost && invalid) s.state.estimate_valid = false;
        const double patience = invalid ? 0.1 : DockConfig{}.blind_s + 0.1;  // while it sees the markers, it can do without vision for a moment
        if (lost && s.time > lost_since + patience && s.time < lost_since + patience + 1.2 && s.command.phase != DockPhase::kDocked) {
          EXPECT_EQ(s.command.phase, DockPhase::kBackOff);
          EXPECT_GT(s.command.reference.velocity.x, 0.1);  // away from the chest, which faces along x here
          EXPECT_NEAR(s.command.reference.velocity.z, 0.0, 1e-9);
        }
        if (lost_since >= 0.0 && s.time > lost_since + 2.1 && lost) {
          EXPECT_GT(s.offset().x, out_then + 0.2);
        }
      };
      const Outcome out = flight.run();
      EXPECT_TRUE(out.left_because("position lost"));
      EXPECT_GT(out.clearance_m, 0.0);
    }
  }
}

TEST(Docking, LeavesWhenItsPositionJumpsAndStillKnowsWhereTheDockIs) {
  int docked = 0;
  for (unsigned seed = 1; seed <= 10; ++seed) {
    Simulation flight({}, seed);
    flight.meddle = [](Simulation& s) {
      if (s.command.phase == DockPhase::kAbove) s.estimate_jump = {0.3, -0.2, 0.05};
    };
    const Outcome out = flight.run();
    EXPECT_TRUE(out.left_because("the position jumped"));
    EXPECT_GT(out.clearance_m, 0.0);
    docked += out.docked;
  }
  EXPECT_GE(docked, 9);
}

// It must not take the rim of the guides for its seat, and it has to rise before it leaves.
TEST(Docking, DoesNotStayOnTheRimOfTheGuides) {
  Follower drone;
  drone.floor_m = 0.02;
  ASSERT_TRUE(drone.fly_until(DockPhase::kBackOff));
  EXPECT_EQ(drone.docking.reason(), "did not get down");
  const double out = drone.offset().x;
  while (drone.command.phase == DockPhase::kBackOff && drone.state.time_s < 60.0) {
    drone.step();
    if (drone.offset().z < 0.022) {
      EXPECT_LT(drone.offset().x, out + 0.01);
    }
    EXPECT_LT(drone.offset().z, 0.08);
  }
  EXPECT_TRUE(drone.fly_until(DockPhase::kGaveUp, 120.0));
  EXPECT_FALSE(drone.command.request_land);
}

// The battery, or somebody who wants it to land. It must not come down in front of the chest.
TEST(Docking, LeavesWhenItIsToldToAndDoesNotTryAgain) {
  for (const DockPhase phase : {DockPhase::kSearch, DockPhase::kAlign, DockPhase::kAbove}) {
    Follower drone;
    ASSERT_TRUE(drone.fly_until(phase));
    drone.docking.leave("the battery ran low");
    drone.docking.leave("the battery ran low");  // it is said again and again
    ASSERT_TRUE(drone.fly_until(DockPhase::kGaveUp, 6.0)) << to_string(phase);
    EXPECT_EQ(drone.docking.reason(), "the battery ran low");
    EXPECT_GT(drone.offset().x, 0.9);
  }
  Follower drone;  // about to sit, that is the quicker way to safety
  ASSERT_TRUE(drone.fly_until(DockPhase::kDown));
  while (drone.offset().z >= DockConfig{}.no_return_m) drone.step();
  drone.docking.leave("the battery ran low");
  EXPECT_TRUE(drone.fly_until(DockPhase::kDocked, 1.0));
}

TEST(Docking, WaitsNoFurtherOutThanThereIsRoom) {
  Follower drone;
  drone.state.position = from_dock(drone.dock, {0.8, 0.0, 0.05});
  DockPlace place;
  place.position = drone.dock.position;
  place.yaw = drone.dock.yaw;
  place.standing = true;
  drone.docking.start(place, drone.state, 0.8);
  drone.command = drone.docking.update(drone.state, Trust::kGood);
  double furthest = 0.0;
  while (drone.state.time_s < 40.0 && drone.command.phase != DockPhase::kDocked) {
    drone.step();
    furthest = std::max(furthest, drone.offset().x);
  }
  EXPECT_EQ(drone.command.phase, DockPhase::kDocked) << drone.docking.reason();
  EXPECT_LT(furthest, 0.9);
  drone.markers = false;
  drone.docking.start(place, drone.state, 0.8);
  while (drone.state.time_s < 80.0 && drone.command.phase != DockPhase::kGaveUp) {
    drone.step();
    furthest = std::max(furthest, drone.offset().x);
  }
  EXPECT_LT(furthest, 0.95);
}

// They walk on while it is near. Whoever follows them has to start before they are out of reach.
TEST(Docking, GivesUpSoonWhenTheOperatorWalksOn) {
  Conditions how;
  how.walks_in = DockPhase::kAlign;
  how.walks_after_s = 2.0;
  how.walks_towards = kPi;
  for (unsigned seed = 1; seed <= 5; ++seed) {
    Simulation flight(how, seed);
    double since = -1.0;
    while (flight.time < 60.0 && (flight.command.phase != DockPhase::kGaveUp || since < 0.0)) {
      flight.step();
      if (since < 0.0 && flight.walking()) since = flight.time;
    }
    EXPECT_EQ(flight.command.phase, DockPhase::kGaveUp);
    EXPECT_LT(flight.time - since, 2.5);
  }
}

// The real pilot also decides after every depth picture, 15 times a second and with the state it already had. That must not make it forget what pushes it.
TEST(Docking, FeelsAPushAlsoBetweenPictures) {
  Conditions how;
  how.push = 0.03;
  int docked = 0, at_once = 0;
  for (unsigned seed = 1; seed <= 30; ++seed) {
    Simulation flight(how, seed);
    double next = 0.0;
    flight.meddle = [&next](Simulation& s) {
      if (s.time < next) return;
      next = s.time + 1.0 / 15;
      VehicleState again = s.state;
      again.time_s = s.time - Simulation::kUpdate;  // that is, no time has passed since the last decision
      s.docking.update(again, s.trust);
    };
    const Outcome out = flight.run();
    docked += out.docked;
    at_once += out.docked && out.tries == 1;
  }
  EXPECT_GE(docked, 26);
  EXPECT_GE(at_once, 18);  // without that it is one in ten
}

// Somebody who sets off just when the drone goes down cannot be noticed: it sits 0.3 s later. But it must not take longer than that and then
// call the rim of the guides on a walking person its seat. So long after they set off a person walks at about 0.5 m/s.
TEST(Docking, DoesNotSitDownLongAfterTheOperatorHasSetOff) {
  double latest = 0.0;
  int set_off = 0, sat = 0, bad_seats = 0;
  for (const DockPhase phase : {DockPhase::kAbove, DockPhase::kDown}) {
    for (const double ease : {0.0, 0.3}) {  // from one moment to the next, or as people do
      for (unsigned seed = 1; seed <= 60; ++seed) {
        Conditions how;
        how.walks_in = phase;
        how.walks_after_s = (seed % 12) * (phase == DockPhase::kAbove ? 0.08 : 0.01);
        how.walks_towards = (seed % 4) * kPi / 2.0;
        how.walk_ease = ease;
        Simulation flight(how, seed);
        const Outcome out = flight.run(60.0);
        set_off += !out.docked || out.walking_at_docking;
        if (!out.walking_at_docking) continue;
        ++sat;
        bad_seats += !out.seated || out.entry_m > 0.02;
        latest = std::max(latest, flight.walked_s());
      }
    }
  }
  printf("operator set off in %d flights, it sat down on %d of them, %d not well, at the latest %.2f s after\n", set_off, sat, bad_seats, latest);
  EXPECT_LT(latest, 0.9);
  EXPECT_LE(bad_seats, set_off / 15);
}
