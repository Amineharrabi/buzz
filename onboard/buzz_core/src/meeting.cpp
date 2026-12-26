#include "buzz/meeting.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace buzz {
namespace {

constexpr double kPi = 3.14159265358979, kInfinity = std::numeric_limits<double>::infinity();

Vec3 along(const Vec3& from, const Vec3& way, double d) { return from + Vec3{way.x * d, way.y * d, way.z * d}; }
double dot_xy(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y; }
Vec3 ahead_of(double yaw) { return {std::cos(yaw), std::sin(yaw), 0.0}; }

}  // namespace

// Since the last news. Nobody walks straight on for much longer than this.
double Meeting::age_s(double now_s) const { return place_->standing ? 0.0 : std::clamp(now_s - place_->time_s, 0.0, 0.5); }

Vec3 Meeting::body(double now_s) const { return along(along(place_->position, place_->velocity, age_s(now_s)), ahead_of(place_->yaw), -config_.body_behind_m); }

// The dock, or where it will be when the drone has got to where it was sent, which is on this side of it.
Vec3 Meeting::centre(const Vec3& out, double now_s) const {
  const double speed = norm_xy(place_->velocity), behind = speed > 1e-6 ? std::max(0.0, -dot_xy(out, place_->velocity) / speed) : 0.0;
  const double lead = config_.lead_s + behind * (config_.lead_behind_s - config_.lead_s);
  return along(place_->position, place_->velocity, place_->standing ? 0.0 : lead + age_s(now_s)) + Vec3{0.0, 0.0, config_.above_m};
}

// In front, the drone can dock. While they walk it only has to keep up, and to be out of their way.
double Meeting::cost_of(const Vec3& out, double far_m) const {
  if (place_->standing) return 1.0 - dot_xy(out, ahead_of(place_->yaw)) + 0.1 * far_m;
  const double speed = norm_xy(place_->velocity);
  return far_m + (speed > config_.walks_m_s && dot_xy(out, place_->velocity) > config_.in_way_cos * speed ? config_.in_way_m : 0.0);
}

// Around somebody who stands. A drone that is nearer than that already may go anywhere but nearer.
bool Meeting::clear_of_body(const Vec3& from, const Vec3& to, double now_s) const {
  constexpr double kSlack = 0.01;
  const Vec3 way = to - from, there = body(now_s) - from;
  const double length2 = dot_xy(way, way), t = length2 > 1e-9 ? std::clamp(dot_xy(there, way) / length2, 0.0, 1.0) : 0.0;
  return norm_xy(along(there, way, -t)) >= std::min(config_.clear_of_body_m, norm_xy(there)) - kSlack;
}

// Flown ahead in a few steps, because both move, and a drone that has to turn round first does not get far. to: from the middle of their body.
double Meeting::passes_at(const VehicleState& drone, const Vec3& to, bool goes_along, double fastest_m_s, double now_s) const {
  constexpr double kStep = 0.1, kAhead = 2.0, kGain = 1.5;  // the last is that of the autopilot
  const Vec3 walk = place_->velocity;
  Vec3 at = drone.position - body(now_s), speed = drone.velocity, target = to;
  double nearest = norm_xy(at);
  for (double t = kStep; t <= kAhead; t += kStep) {
    if (t > config_.starts_late_s) {
      Vec3 want = along(goes_along ? walk : Vec3{}, target - at, kGain);
      if (const double fast = norm_xy(want); fast > fastest_m_s) want = along({}, want, fastest_m_s / fast);
      const Vec3 change = want - speed;
      speed = along(speed, change, std::min(1.0, config_.gets_going_m_s2 * kStep / std::max(1e-6, norm_xy(change))));
    }
    at = along(at, speed - walk, kStep);
    if (!goes_along) target = along(target, walk, -kStep);
    nearest = std::min(nearest, norm_xy(at));
  }
  return nearest;
}

// In this direction from the operator, if there is room for the drone and nothing between them.
std::optional<Vec3> Meeting::free_place(const VoxelMap& map, const Vec3& out, double distance_m, double now_s) const {
  constexpr double kSlack = 0.1;  // the map is only this exact
  const Vec3 middle = centre(out, now_s), p = along(middle, out, distance_m), body = along(middle, ahead_of(place_->yaw), -config_.body_behind_m);
  if (map.blocked(map.cell(p)) || !map.clear_line(p, along(body, out, config_.body_radius_m + kSlack))) return std::nullopt;
  return p;
}

std::optional<Vec3> Meeting::point(const VoxelMap& map, const Vec3& drone, double now_s) const {
  if (!place_) return std::nullopt;
  std::optional<Vec3> best;
  double least = kInfinity;
  for (const double distance : {config_.distance_m, config_.nearer_m, config_.nearest_m}) {
    if (best && !place_->standing) break;
    for (int i = 0; i < config_.directions; ++i) {
      if (distance == config_.nearest_m && (i != 0 || !place_->standing)) break;
      const Vec3 out = ahead_of(place_->yaw + 2 * kPi * i / config_.directions);
      const auto p = free_place(map, out, distance, now_s);
      if (!p) continue;
      // Close in front of somebody who stands is better than further away beside them, where it cannot dock.
      const double cost = cost_of(out, norm(*p - drone)) + (place_->standing ? 0.1 * (config_.distance_m - distance) : 0.0);
      if (cost < least) {
        least = cost;
        best = p;
      }
    }
  }
  return best;
}

std::optional<Vec3> Meeting::straight_to(const VoxelMap& map, const VehicleState& drone, const Vec3& bound_for, double now_s) const {
  if (!place_) return std::nullopt;
  return place_->standing ? further_round(map, drone, now_s) : out_of_their_way(map, drone, bound_for, now_s);
}

std::optional<Vec3> Meeting::further_round(const VoxelMap& map, const VehicleState& drone, double now_s) const {
  const auto reachable = [&](const Vec3& p) { return clear_of_body(drone.position, p, now_s) && map.clear_line(drone.position, p); };
  const auto wanted = point(map, drone.position, now_s);
  if (!wanted || reachable(*wanted)) return wanted;
  const Vec3 to = drone.position - place_->position;
  const double far = std::max(1e-6, norm_xy(to));
  double least = cost_of({to.x / far, to.y / far, 0.0}, 0.0) - config_.worth_going_m;
  std::optional<Vec3> best;
  for (const double distance : {config_.distance_m, config_.nearer_m}) {
    if (best) break;
    for (int i = 0; i < config_.directions; ++i) {
      const Vec3 out = ahead_of(place_->yaw + 2 * kPi * i / config_.directions);
      const auto p = free_place(map, out, distance, now_s);
      if (!p || !reachable(*p)) continue;
      const double cost = cost_of(out, norm(*p - drone.position)) + (map.seen_line(drone.position, *p) ? 0.0 : config_.unseen_m);
      if (cost < least) {
        least = cost;
        best = p;
      }
    }
  }
  return best;
}

// The first direction is the side the drone is on. So it follows straight behind them, and does not change its mind with every step they take.
std::optional<Vec3> Meeting::out_of_their_way(const VoxelMap& map, const VehicleState& drone, const Vec3& bound_for, double now_s) const {
  const Vec3 to = drone.position - along(place_->position, place_->velocity, age_s(now_s)), back = ahead_of(place_->yaw);
  std::optional<Vec3> best;
  double least = kInfinity;
  const Vec3 course = bound_for - drone.position;
  const auto consider = [&](const Vec3& p, double cost, double passes) {
    // Two ways that are about as good would otherwise take turns, and it would get nowhere on both.
    const Vec3 way = p - drone.position;
    const double both = norm_xy(way) * norm_xy(course);
    if (norm_xy(course) > 0.1 && both > 1e-6) cost += config_.stays_m * (1.0 - dot_xy(way, course) / both) / 2.0;
    cost += config_.shyness * std::max(0.0, config_.clear_of_body_m - passes) + config_.fear * std::max(0.0, config_.body_radius_m - passes);
    cost += norm(p - drone.position) + (map.seen_line(drone.position, p) ? 0.0 : config_.unseen_m);
    if (cost >= least) return;
    least = cost;
    best = p;
  };
  for (const double distance : {config_.distance_m, config_.nearer_m}) {
    if (best) break;
    for (int i = 0; i < config_.directions; ++i) {
      const Vec3 out = ahead_of(std::atan2(to.y, to.x) + 2 * kPi * i / config_.directions);
      const auto p = free_place(map, out, distance, now_s);
      const Vec3 from_body = along(along({}, out, distance), back, config_.body_behind_m);
      if (p && map.clear_line(drone.position, *p)) consider(*p, cost_of(out, 0.0), passes_at(drone, from_body, true, config_.fastest_m_s, now_s));
    }
  }
  // Or to one side of the way they walk, and stay there until they have passed. Where walls leave no other choice that is close to one of them.
  const Vec3 them = body(now_s), apart = drone.position - them;
  const double speed = norm_xy(place_->velocity), far = norm_xy(apart);
  if (speed < config_.walks_m_s || far > config_.lets_pass_m || dot_xy(place_->velocity, apart) < config_.in_way_cos * speed * far) return best;
  const Vec3 aside{-place_->velocity.y / speed, place_->velocity.x / speed, 0.0};
  for (const double step : {-0.8, -0.6, -0.4, -0.2, 0.0, 0.2, 0.4, 0.6, 0.8}) {
    const Vec3 p = along(drone.position, aside, step);
    const double fastest = map.narrow(map.cell(p)) ? config_.narrow_m_s : config_.fastest_m_s;
    if (!map.blocked(map.cell(p)) && map.clear_line(drone.position, p)) consider(p, 0.0, passes_at(drone, p - them, false, fastest, now_s));
  }
  return best;
}

std::optional<double> Meeting::room_in_front(const VoxelMap& map, const Vec3& drone, double most_m, double nearer_m) const {
  constexpr double kInFront = 0.5;  // rad. On a wider arc around the operator the drone would not know what is there
  constexpr double kStep = 0.05;
  if (!place_) return std::nullopt;
  const Vec3 to = drone - place_->position, out = ahead_of(place_->yaw), dock = place_->position + Vec3{0.0, 0.0, config_.above_m};
  if (std::acos(std::clamp(dot_xy(to, out) / std::max(1e-6, norm_xy(to)), -1.0, 1.0)) > kInFront) return std::nullopt;
  for (double wait = most_m; wait >= config_.nearest_m - 1e-9; wait -= kStep) {
    const Vec3 there = along(dock, out, wait);
    if (map.clear_line(drone, there) && map.clear_line(there, along(dock, out, nearer_m))) return wait;
  }
  return std::nullopt;
}

Vec3 Meeting::edge(const Vec3& outside, const Vec3& inside) const {
  Vec3 far = outside, near = inside;
  for (int i = 0; i < 12; ++i) {
    const Vec3 middle{(far.x + near.x) / 2, (far.y + near.y) / 2, (far.z + near.z) / 2};
    (norm(middle - place_->position) < config_.distance_m ? near : far) = middle;
  }
  return far;
}

}  // namespace buzz
