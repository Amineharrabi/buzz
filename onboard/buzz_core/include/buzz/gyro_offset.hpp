// Every gyro reads a little off zero, by a different amount at each start. Measures that while the drone stands still.
#pragma once

#include <array>
#include <optional>

namespace buzz {

struct GyroOffsetConfig {
  double window_s{2.0};
  double most_turning{0.03};       // rad/s, a larger average is real movement
  double most_gyro_spread{0.004};  // rad/s, standard deviation
  double most_accel_spread{0.05};  // m/s^2, standard deviation
};

class GyroOffset {
 public:
  explicit GyroOffset(const GyroOffsetConfig& config = {}) : config_(config) {}

  // Feed every reading: acceleration in m/s^2, body rate in rad/s.
  void add(double time_s, const std::array<double, 3>& acceleration, const std::array<double, 3>& body_rate);

  // The offset in rad/s once the drone stood still for a whole window, empty before.
  const std::optional<std::array<double, 3>>& value() const { return value_; }

 private:
  void finish_window();

  GyroOffsetConfig config_;
  double began_s_{-1.0};
  int count_{0};
  std::array<double, 6> mean_{};    // body rate, then acceleration
  std::array<double, 6> spread_{};  // sum of squared differences from the mean
  std::optional<std::array<double, 3>> value_;
};

}  // namespace buzz
