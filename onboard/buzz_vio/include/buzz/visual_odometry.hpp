// Position from two cameras and an IMU. Wraps OKVIS2-X, but shows none of its types,
// so the package behind it can be replaced without touching the rest of the drone.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace buzz {

enum class Tracking { kGood, kWeak, kLost };

struct OdometryEstimate {
  std::int64_t stamp_ns{0};
  // Frame: origin where the estimator started, z up, x along the drone's nose at that moment.
  std::array<double, 3> position{};
  std::array<double, 3> velocity{};
  std::array<double, 4> orientation{1.0, 0.0, 0.0, 0.0};  // w, x, y, z
  std::array<double, 3> body_rate{};
  std::array<double, 3> gyro_offset{};  // rad/s, what it believes the gyro reads too much
  Tracking tracking{Tracking::kLost};
};

struct GreyImage {
  const std::uint8_t* pixels{nullptr};
  int width{0};
  int height{0};
};

class VisualOdometry {
 public:
  using Callback = std::function<void(const OdometryEstimate&)>;

  // The callback runs on the estimator's own thread. With wait_for_every_frame, input blocks until the
  // estimator has caught up, which is for replaying recordings, never for flying.
  // A known gyro offset (rad/s) keeps the heading from turning away. An estimator that starts in flight without one can go badly wrong (D80).
  VisualOdometry(const std::string& settings_file, const std::string& vocabulary_dir, Callback callback,
                 bool wait_for_every_frame = false, const std::optional<std::array<double, 3>>& gyro_offset = std::nullopt);
  ~VisualOdometry();
  VisualOdometry(const VisualOdometry&) = delete;
  VisualOdometry& operator=(const VisualOdometry&) = delete;

  // Acceleration in m/s^2 and body rate in rad/s, x forward, y left, z up.
  void add_imu(std::int64_t stamp_ns, const std::array<double, 3>& acceleration, const std::array<double, 3>& body_rate);

  // Copies both images. Returns false if the estimator is behind and a frame was dropped.
  bool add_stereo(std::int64_t stamp_ns, const GreyImage& left, const GreyImage& right);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace buzz
