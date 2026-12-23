// Coordinate frames. Buzz uses ENU (x east, y north, z up) everywhere; PX4 uses NED.
// This is the only place that converts between them.
#pragma once

#include <cmath>

namespace buzz {

struct Vec3 {
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

inline Vec3 operator-(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator+(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline double norm(const Vec3& v) { return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }
inline double norm_xy(const Vec3& v) { return std::hypot(v.x, v.y); }
inline bool is_finite(const Vec3& v) {
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

// The swap is its own inverse, so one function serves both directions.
inline Vec3 swap_enu_ned(const Vec3& v) { return {v.y, v.x, -v.z}; }

// Wrap an angle to (-pi, pi].
inline double wrap_angle(double a) {
  constexpr double kPi = 3.14159265358979323846;
  a = std::fmod(a + kPi, 2.0 * kPi);
  if (a <= 0.0) a += 2.0 * kPi;
  return a - kPi;
}

// Heading: ENU yaw is counter-clockwise from east, NED yaw is clockwise from north.
inline double swap_yaw_enu_ned(double yaw) {
  constexpr double kHalfPi = 1.57079632679489661923;
  return wrap_angle(kHalfPi - yaw);
}

}  // namespace buzz
