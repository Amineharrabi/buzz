#include "buzz/path_follower.hpp"

#include <algorithm>
#include <cmath>

namespace buzz {
namespace {

Vec3 scaled(const Vec3& v, double f) { return {v.x * f, v.y * f, v.z * f}; }
double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

}  // namespace

void PathFollower::start(std::vector<Vec3> path, double yaw, double end_speed) {
  if (path.empty()) return;
  end_speed_ = end_speed;
  const Vec3 old_velocity = reference_.velocity;
  path_ = std::move(path);
  marks_.assign(1, 0.0);
  for (std::size_t i = 1; i < path_.size(); ++i) marks_.push_back(marks_.back() + norm(path_[i] - path_[i - 1]));
  total_ = marks_.back();
  along_ = 0.0;
  // Keep only the part of the current speed that points along the new path.
  speed_ = 0.0;
  if (total_ > 1e-6) {
    const Vec3 ahead = point_at(std::min(total_, 0.2)) - path_.front();
    const double length = norm(ahead);
    if (length > 1e-6) speed_ = std::max(0.0, dot(old_velocity, ahead) / length);
  }
  reference_.position = path_.front();
  reference_.yaw = yaw;
}

void PathFollower::hold(const Vec3& point, double yaw) {
  start({point}, yaw);
  reference_.velocity = {};
}

void PathFollower::take_over(const Reference& moving) {
  hold(moving.position, moving.yaw);
  reference_.velocity = moving.velocity;
}

void PathFollower::face(double yaw, double dt) {
  const double most = config_.turn_rate * dt;
  reference_.yaw = wrap_angle(reference_.yaw + std::clamp(wrap_angle(yaw - reference_.yaw), -most, most));
}

Vec3 PathFollower::point_at(double along) const {
  if (path_.size() == 1 || along <= 0.0) return path_.front();
  if (along >= total_) return path_.back();
  const auto it = std::upper_bound(marks_.begin(), marks_.end(), along);
  const auto i = static_cast<std::size_t>(it - marks_.begin());
  const double length = marks_[i] - marks_[i - 1];
  const double t = length > 1e-9 ? (along - marks_[i - 1]) / length : 1.0;
  return path_[i - 1] + scaled(path_[i] - path_[i - 1], t);
}

std::vector<Vec3> PathFollower::remaining_path() const {
  std::vector<Vec3> rest{reference_.position};
  for (std::size_t i = 0; i < path_.size(); ++i) {
    if (marks_[i] > along_ + 1e-6) rest.push_back(path_[i]);
  }
  return rest;
}

double PathFollower::allowed_speed(const Vec3& drone, double speed_limit, const VoxelMap* map) const {
  const auto stop_within = [&](double distance, double final_speed) {
    return std::sqrt(2.0 * config_.braking * std::max(0.0, distance) + final_speed * final_speed);
  };
  if (norm(reference_.position - drone) > config_.max_lag_m + config_.lag_s * std::max(0.0, speed_limit - config_.lag_speed)) return 0.0;
  double speed = std::min(speed_limit, stop_within(total_ - along_, end_speed_));
  for (std::size_t i = 1; i + 1 < path_.size(); ++i) {
    if (marks_[i] <= along_) continue;
    const Vec3 in = path_[i] - path_[i - 1], out = path_[i + 1] - path_[i];
    const double lengths = norm(in) * norm(out);
    const double turn = lengths > 1e-9 ? std::acos(std::clamp(dot(in, out) / lengths, -1.0, 1.0)) : 0.0;
    speed = std::min(speed, stop_within(marks_[i] - along_, std::max(0.2, config_.max_speed * (1.0 - turn / 1.2))));
  }
  if (map != nullptr) {
    constexpr double kStep = 0.1, kSight = 1.5;
    // After touching something the drone starts inside the forbidden zone. It may creep out of it, not go deeper.
    bool escaping = map->blocked(map->cell(reference_.position));
    if (escaping) speed = std::min(speed, config_.creep_speed);
    for (double d = kStep; d <= kSight && along_ + d <= total_ + kStep; d += kStep) {
      const Cell c = map->cell(point_at(along_ + d));
      if (escaping && map->blocked(c) && !map->occupied(c)) continue;
      escaping = false;
      if (map->blocked(c)) return std::min(speed, stop_within(d - 2 * kStep, 0.0) * (d > 2 * kStep ? 1.0 : 0.0));
      if (map->narrow(c)) speed = std::min(speed, stop_within(d - 2 * kStep, config_.narrow_speed));
      if (!map->known(c)) return std::min(speed, stop_within(d - 2 * kStep, config_.creep_speed));
    }
  }
  return speed;
}

Reference PathFollower::update(double dt, const Vec3& drone, double drone_yaw, double speed_limit, const VoxelMap* map, bool turn_to_path, double acceleration) {
  if (path_.empty()) return reference_;
  double allowed = allowed_speed(drone, speed_limit, map);
  if (turn_to_path && !arrived()) {
    const Vec3 ahead = point_at(std::min(total_, along_ + config_.look_ahead_m)) - reference_.position;
    if (norm_xy(ahead) > 0.15) {
      const double bearing = std::atan2(ahead.y, ahead.x);
      const double error = wrap_angle(bearing - reference_.yaw);
      face(bearing, dt);
      // Slower the further the nose is off, so the drone always looks where it is going. The real nose counts, not only the command.
      const double off = std::max(std::abs(error), std::abs(wrap_angle(bearing - drone_yaw)));
      allowed *= std::max(0.0, 1.0 - off / config_.turn_first_rad);
    }
  }
  speed_ = allowed > speed_ ? std::min(allowed, speed_ + (acceleration > 0.0 ? acceleration : config_.acceleration) * dt)
                            : std::max(allowed, speed_ - 2.0 * config_.braking * dt);
  const double next = std::min(total_, along_ + speed_ * dt);
  const Vec3 position = point_at(next);
  reference_.velocity = dt > 0.0 ? scaled(position - reference_.position, 1.0 / dt) : Vec3{};
  reference_.position = position;
  along_ = next;
  if (arrived()) speed_ = 0.0;
  return reference_;
}

bool PathFollower::blocked_within(const VoxelMap& map, double distance_m) const {
  for (double d = 0.1; d <= distance_m && along_ + d <= total_; d += 0.1) {
    if (map.blocked(map.cell(point_at(along_ + d)))) return true;
  }
  return false;
}

}  // namespace buzz
