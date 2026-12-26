#include "buzz/marker_pose.hpp"

#include <cmath>

namespace buzz {

namespace {

using Matrix = std::array<double, 9>;

Matrix times(const Matrix& a, const Matrix& b) {
  Matrix out{};
  for (std::size_t r = 0; r < 3; ++r) {
    for (std::size_t c = 0; c < 3; ++c) out[3 * r + c] = a[3 * r] * b[c] + a[3 * r + 1] * b[3 + c] + a[3 * r + 2] * b[6 + c];
  }
  return out;
}

// By the largest of the four parts, which never divides by something near zero.
Quaternion to_quaternion(const Matrix& m) {
  const double trace = m[0] + m[4] + m[8];
  if (trace > 0.0) {
    const double s = 2.0 * std::sqrt(1.0 + trace);
    return {s / 4, (m[7] - m[5]) / s, (m[2] - m[6]) / s, (m[3] - m[1]) / s};
  }
  if (m[0] > m[4] && m[0] > m[8]) {
    const double s = 2.0 * std::sqrt(1.0 + m[0] - m[4] - m[8]);
    return {(m[7] - m[5]) / s, s / 4, (m[1] + m[3]) / s, (m[2] + m[6]) / s};
  }
  if (m[4] > m[8]) {
    const double s = 2.0 * std::sqrt(1.0 + m[4] - m[0] - m[8]);
    return {(m[2] - m[6]) / s, (m[1] + m[3]) / s, s / 4, (m[5] + m[7]) / s};
  }
  const double s = 2.0 * std::sqrt(1.0 + m[8] - m[0] - m[4]);
  return {(m[3] - m[1]) / s, (m[2] + m[6]) / s, (m[5] + m[7]) / s, s / 4};
}

}  // namespace

Pose marker_in_body(const std::array<double, 9>& turn, const Vec3& place, const MarkerCamera& camera, bool left) {
  constexpr Matrix kCameraToBody{0, 0, 1, -1, 0, 0, 0, -1, 0};
  constexpr Matrix kOursToTheirs{0, 1, 0, 0, 0, -1, -1, 0, 0};  // marker with x out of its front to marker with z away from the reader
  const Vec3 position{place.z + camera.forward_m, -place.x + (left ? camera.half_base_m : -camera.half_base_m), -place.y};
  return {position, to_quaternion(times(kCameraToBody, times(turn, kOursToTheirs)))};
}

}  // namespace buzz
