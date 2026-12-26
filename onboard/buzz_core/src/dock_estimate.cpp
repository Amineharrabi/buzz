#include "buzz/dock_estimate.hpp"

#include <algorithm>
#include <cmath>

namespace buzz {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kSameMoment = 0.005;  // two cameras that take their pictures together

double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 cross(const Vec3& a, const Vec3& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
Vec3 scaled(const Vec3& v, double f) { return {v.x * f, v.y * f, v.z * f}; }

Vec3 turned(const Vec3& v, double yaw) {
  const double c = std::cos(yaw), s = std::sin(yaw);
  return {c * v.x - s * v.y, s * v.x + c * v.y, v.z};
}

}  // namespace

Vec3 from_dock(const DockFix& dock, const Vec3& place) { return dock.position + turned(place, dock.yaw); }
Vec3 to_dock(const DockFix& dock, const Vec3& place) { return turned(place - dock.position, -dock.yaw); }

Vec3 DockEstimate::position(const Row& mean) { return Vec3{mean[0], mean[1], mean[2]} + turned({mean[4], mean[5], mean[6]}, mean[3]); }

struct DockEstimate::Sight {
  Vec3 at{};                     // the marker, in the frame of the position estimate
  Vec3 place{};                  // and on the board
  std::array<Vec3, 3> axes{};    // along the line of sight, and two across
  std::array<double, 3> error{};

  // Where the marker is expected, and how that changes with the dock's heading.
  Vec3 expected(const Row& mean) const { return position(mean) + turned(place, mean[3]); }
  Vec3 swing(const Row& mean) const {
    const Vec3 arm = turned(place + Vec3{mean[4], mean[5], mean[6]}, mean[3]);
    return {-arm.y, arm.x, 0.0};
  }
  // What one axis measures of position and heading.
  Row slope(const Row& mean, std::size_t axis) const {
    const Vec3 &a = axes[axis], own = turned(a, -mean[3]);
    return {a.x, a.y, a.z, dot(a, swing(mean)), own.x, own.y, own.z, 0.0, 0.0, 0.0};
  }
};

void DockEstimate::restart(double yaw) {
  belief_ = {};
  belief_.mean[3] = yaw;
  agreed_ = refused_ = 0;
}

void DockEstimate::begin(const Sight& sight, double time_s) {
  const double yaw = belief_.mean[3], turn = config_.place_yaw_error * config_.place_yaw_error;
  belief_ = {};
  belief_.time_s = time_s;
  const Vec3 position = sight.at - turned(sight.place, yaw);
  belief_.mean = {position.x, position.y, position.z, yaw};
  const Vec3 arm = scaled(sight.swing(belief_.mean), -1.0);
  const Row lever{arm.x, arm.y, arm.z, 1.0};
  for (std::size_t i = 0; i < 4; ++i) {
    for (std::size_t k = 0; k < 4; ++k) belief_.spread[i][k] = turn * lever[i] * lever[k];
  }
  for (std::size_t a = 0; a < 3; ++a) {
    const std::array<double, 3> axis{sight.axes[a].x, sight.axes[a].y, sight.axes[a].z};
    for (std::size_t i = 0; i < 3; ++i) {
      for (std::size_t k = 0; k < 3; ++k) belief_.spread[i][k] += sight.error[a] * sight.error[a] * axis[i] * axis[k];
    }
  }
  const Row stirred = stir();
  const std::array<Vec3, 3> own{turned({1.0, 0.0, 0.0}, yaw), turned({0.0, 1.0, 0.0}, yaw), Vec3{0.0, 0.0, 1.0}};
  for (std::size_t a = 0; a < 3; ++a) {
    // Nobody knows yet which part of the way from the middle of the swing this is.
    const std::array<double, 3> axis{own[a].x, own[a].y, own[a].z};
    for (std::size_t i = 0; i < 3; ++i) {
      for (std::size_t k = 0; k < 3; ++k) belief_.spread[i][k] += stirred[a + 4] * axis[i] * axis[k];
      belief_.spread[i][a + 4] = belief_.spread[a + 4][i] = -stirred[a + 4] * axis[i];
    }
    belief_.spread[a + 4][a + 4] = stirred[a + 4];
    belief_.spread[a + 7][a + 7] = stirred[a + 7];
  }
  agreed_ = 1;
  refused_ = 0;
}

DockEstimate::Row DockEstimate::stir() const {
  const double rate = 2.0 * kPi * config_.sway_hz;
  const std::array<double, 3> size{config_.sway_m.x, config_.sway_m.y, config_.sway_m.z};
  Row out{};
  for (std::size_t i = 0; i < 3; ++i) {
    out[i + 4] = size[i] * size[i];
    out[i + 7] = out[i + 4] * rate * rate;
  }
  return out;
}

// A swing with damping, pushed at random just so much that its typical size stays the same.
DockEstimate::Belief DockEstimate::ahead(const Belief& from, double dt) const {
  if (dt <= 0.0) return from;
  const double rate = 2.0 * kPi * config_.sway_hz, fades = config_.sway_damping * rate, swings = std::sqrt(rate * rate - fades * fades);
  const double fade = std::exp(-fades * dt), c = std::cos(swings * dt), s = std::sin(swings * dt) / swings;
  const double stay = fade * (c + fades * s), go = fade * s, back = -fade * rate * rate * s, keep = fade * (c - fades * s);
  Row to_place{}, to_speed{};  // what the new distance and speed take from the old ones
  Belief out = from;
  out.time_s += dt;
  const auto swing = [&](Row& row) {
    for (std::size_t i = 0; i < 3; ++i) {
      to_place[i] = stay * row[i + 4] + go * row[i + 7];
      to_speed[i] = back * row[i + 4] + keep * row[i + 7];
    }
    for (std::size_t i = 0; i < 3; ++i) {
      row[i + 4] = to_place[i];
      row[i + 7] = to_speed[i];
    }
  };
  swing(out.mean);
  for (Row& row : out.spread) swing(row);
  for (std::size_t i = 0; i < kSize; ++i) {
    for (std::size_t k = 0; k < i; ++k) std::swap(out.spread[i][k], out.spread[k][i]);
  }
  for (Row& row : out.spread) swing(row);
  const Row stirred = stir();
  for (std::size_t i = 0; i < 3; ++i) {
    const double sway = stirred[i + 4], speed = stirred[i + 7];
    out.spread[i][i] += config_.wander * config_.wander * dt;
    out.spread[i + 4][i + 4] += sway - stay * stay * sway - go * go * speed;
    out.spread[i + 7][i + 7] += speed - back * back * sway - keep * keep * speed;
    out.spread[i + 4][i + 7] -= stay * back * sway + go * keep * speed;
    out.spread[i + 7][i + 4] = out.spread[i + 4][i + 7];
  }
  out.spread[3][3] += config_.sway_turn * config_.sway_turn * dt;
  return out;
}

bool DockEstimate::see(const MarkerSeen& marker, const Pose& eye) {
  const auto known = std::find_if(config_.markers.begin(), config_.markers.end(), [&](const DockMarker& m) { return m.id == marker.id; });
  if (known == config_.markers.end() || !std::isfinite(marker.time_s) || !is_finite(marker.position)) return false;
  const Vec3 ray = marker.position - Vec3{config_.camera_ahead_m, 0.0, 0.0};
  const double far = norm(ray);
  if (ray.x < 0.01 || marker.time_s < belief_.time_s) return false;

  Sight sight;
  sight.at = eye.position + rotate(eye.attitude, marker.position);
  sight.place = known->place;
  sight.axes[0] = rotate(eye.attitude, scaled(ray, 1.0 / far));
  const double level = norm_xy(sight.axes[0]);
  sight.axes[1] = {-sight.axes[0].y / level, sight.axes[0].x / level, 0.0};
  sight.axes[2] = cross(sight.axes[0], sight.axes[1]);
  // The distance comes from the size in the picture, so it is much less certain than the direction.
  const double along = std::hypot(config_.corner_px * far * far / (config_.focal_px * known->side_m), config_.size_error * far);
  const double across = std::hypot(config_.corner_px * far / (2.0 * config_.focal_px), config_.aim_rad * far);
  sight.error = {std::hypot(config_.least_error_m, along), std::hypot(config_.least_error_m, across), std::hypot(config_.least_error_m, across)};
  if (agreed_ == 0) {
    begin(sight, marker.time_s);
    return true;
  }

  Belief next = ahead(belief_, marker.time_s - belief_.time_s);
  const auto spread_along = [&next](const Row& slope) {
    Row out{};
    for (std::size_t i = 0; i < kSize; ++i) {
      for (std::size_t k = 0; k < kSize; ++k) out[i] += next.spread[i][k] * slope[k];
    }
    return out;
  };
  const auto product = [](const Row& a, const Row& b) {
    double sum = 0.0;
    for (std::size_t i = 0; i < kSize; ++i) sum += a[i] * b[i];
    return sum;
  };

  const Vec3 off = sight.at - sight.expected(next.mean);
  double surprise = 0.0;
  for (std::size_t a = 0; a < 3; ++a) {
    const Row slope = sight.slope(next.mean, a);
    const double miss = dot(sight.axes[a], off);
    surprise += miss * miss / (product(slope, spread_along(slope)) + sight.error[a] * sight.error[a]);
  }
  if (surprise > config_.gate * config_.gate && norm(off) > config_.least_gate_m) {
    if (found()) {
      const Vec3 there = sight.at - turned(sight.place, next.mean[3]);
      // What spoils a picture spoils every marker in it, so a moment counts once.
      if (refused_ == 0 || norm(there - refused_at_) > config_.agree_m) refused_ = 1;
      else if (marker.time_s > refused_s_ + kSameMoment) ++refused_;
      refused_s_ = marker.time_s;
      refused_at_ = there;
      if (refused_ < config_.max_refused) return false;
      ++breaks_;
    }
    begin(sight, marker.time_s);
    return false;
  }

  for (std::size_t a = 0; a < 3; ++a) {
    const Row slope = sight.slope(next.mean, a), shared = spread_along(slope);
    const double miss = dot(sight.axes[a], sight.at - sight.expected(next.mean));
    const double total = product(slope, shared) + sight.error[a] * sight.error[a];
    for (std::size_t i = 0; i < kSize; ++i) next.mean[i] += shared[i] / total * miss;
    for (std::size_t i = 0; i < kSize; ++i) {
      for (std::size_t k = 0; k < kSize; ++k) next.spread[i][k] -= shared[i] * shared[k] / total;
    }
  }
  next.mean[3] = wrap_angle(next.mean[3]);
  if (!found() && marker.time_s > belief_.time_s + kSameMoment) ++agreed_;
  belief_ = next;
  refused_ = 0;
  return true;
}

void DockEstimate::carry(const Pose& from, const Pose& to) {
  const double turn = wrap_angle(yaw_of(to.attitude) - yaw_of(from.attitude));
  Row& m = belief_.mean;
  const Vec3 place = to.position + turned(Vec3{m[0], m[1], m[2]} - from.position, turn);
  m[0] = place.x;
  m[1] = place.y;
  m[2] = place.z;
  m[3] = wrap_angle(m[3] + turn);
  refused_ = 0;
}

double DockEstimate::level_error(const Belief& belief) {
  const double yaw = belief.mean[3], c = std::cos(yaw), s = std::sin(yaw);
  const Vec3 swing = turned({belief.mean[4], belief.mean[5], 0.0}, yaw);
  double square = 0.0;
  for (const Row& slope : {Row{1.0, 0.0, 0.0, -swing.y, c, -s}, Row{0.0, 1.0, 0.0, swing.x, s, c}}) {
    for (std::size_t i = 0; i < kSize; ++i) {
      for (std::size_t k = 0; k < kSize; ++k) square += slope[i] * belief.spread[i][k] * slope[k];
    }
  }
  return std::sqrt(std::max(0.0, square));
}

DockFix DockEstimate::at(double time_s) const {
  const Belief then = ahead(belief_, time_s - belief_.time_s);
  const Row& m = then.mean;
  return {position(m), wrap_angle(m[3]), turned({m[7], m[8], m[9]}, m[3]), {m[0], m[1], m[2]}, level_error(then)};
}

}  // namespace buzz
