#include "buzz/pose.hpp"

#include <algorithm>
#include <cmath>

namespace buzz {

Vec3 rotate(const Quaternion& q, const Vec3& v) {
  const Vec3 t{2.0 * (q.y * v.z - q.z * v.y), 2.0 * (q.z * v.x - q.x * v.z), 2.0 * (q.x * v.y - q.y * v.x)};
  return {v.x + q.w * t.x + q.y * t.z - q.z * t.y, v.y + q.w * t.y + q.z * t.x - q.x * t.z, v.z + q.w * t.z + q.x * t.y - q.y * t.x};
}

Quaternion multiply(const Quaternion& a, const Quaternion& b) {
  return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

Quaternion from_yaw(double yaw) { return {std::cos(yaw / 2.0), 0.0, 0.0, std::sin(yaw / 2.0)}; }

double yaw_of(const Quaternion& q) { return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)); }

Quaternion swap_enu_ned(const Quaternion& q) {
  constexpr double kHalf = 0.70710678118654752440;
  // World axes: half a turn about the diagonal between x and y. Body axes: half a turn about x.
  return multiply(multiply({0.0, kHalf, kHalf, 0.0}, q), {0.0, 1.0, 0.0, 0.0});
}

void PoseHistory::add(double time_s, const Pose& pose) {
  if (!entries_.empty() && time_s <= entries_.back().time_s) return;
  entries_.push_back({time_s, pose});
  while (entries_.front().time_s < time_s - keep_s_) entries_.pop_front();
}

std::optional<Pose> PoseHistory::at(double time_s) const {
  if (entries_.empty() || time_s < entries_.front().time_s || time_s > entries_.back().time_s + 0.05) return std::nullopt;
  const auto after = std::lower_bound(entries_.begin(), entries_.end(), time_s, [](const Entry& e, double t) { return e.time_s < t; });
  if (after == entries_.end()) return entries_.back().pose;
  if (after == entries_.begin()) return after->pose;
  const Entry& a = *(after - 1);
  const Entry& b = *after;
  const double t = (time_s - a.time_s) / (b.time_s - a.time_s);
  const auto mix = [t](double p, double q) { return p + t * (q - p); };
  const Quaternion& p = a.pose.attitude;
  Quaternion q = b.pose.attitude;
  if (p.w * q.w + p.x * q.x + p.y * q.y + p.z * q.z < 0.0) q = {-q.w, -q.x, -q.y, -q.z};
  Quaternion m{mix(p.w, q.w), mix(p.x, q.x), mix(p.y, q.y), mix(p.z, q.z)};
  const double n = std::sqrt(m.w * m.w + m.x * m.x + m.y * m.y + m.z * m.z);
  m = {m.w / n, m.x / n, m.y / n, m.z / n};
  const Vec3 &u = a.pose.position, &v = b.pose.position;
  return Pose{{mix(u.x, v.x), mix(u.y, v.y), mix(u.z, v.z)}, m};
}

}  // namespace buzz
