// Positions with attitude, and a short memory of them.
#pragma once

#include <deque>
#include <optional>

#include "buzz/frames.hpp"

namespace buzz {

struct Quaternion {  // body to world
  double w{1.0};
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct Pose {
  Vec3 position{};
  Quaternion attitude{};
};

Vec3 rotate(const Quaternion& q, const Vec3& v);
Quaternion multiply(const Quaternion& a, const Quaternion& b);
Quaternion from_yaw(double yaw);
double yaw_of(const Quaternion& q);

// The same attitude, seen from the other convention: ENU world with x forward, y left, z up body,
// against NED world with x forward, y right, z down body.
Quaternion swap_enu_ned(const Quaternion& q);

// Remembers where the drone was, so a picture can be placed where it was taken and not where it arrived.
class PoseHistory {
 public:
  explicit PoseHistory(double keep_s = 1.5) : keep_s_(keep_s) {}
  void add(double time_s, const Pose& pose);
  // Interpolated. Empty if the time lies outside what is remembered, with 50 ms of slack at the new end.
  std::optional<Pose> at(double time_s) const;

 private:
  struct Entry {
    double time_s;
    Pose pose;
  };
  double keep_s_;
  std::deque<Entry> entries_;
};

}  // namespace buzz
