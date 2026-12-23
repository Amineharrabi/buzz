#include "buzz/gyro_offset.hpp"

#include <cmath>
#include <cstddef>

namespace buzz {

void GyroOffset::add(double time_s, const std::array<double, 3>& acceleration, const std::array<double, 3>& body_rate) {
  if (value_) return;
  if (began_s_ < 0.0) began_s_ = time_s;
  ++count_;
  for (std::size_t i = 0; i < 6; ++i) {
    const double reading = i < 3 ? body_rate[i] : acceleration[i - 3];
    const double before = reading - mean_[i];
    mean_[i] += before / count_;
    spread_[i] += before * (reading - mean_[i]);
  }
  if (time_s - began_s_ >= config_.window_s) finish_window();
}

void GyroOffset::finish_window() {
  bool still = count_ > 1;
  for (std::size_t i = 0; i < 6 && still; ++i) {
    const double spread = std::sqrt(spread_[i] / (count_ - 1));
    still = i < 3 ? spread <= config_.most_gyro_spread && std::abs(mean_[i]) <= config_.most_turning : spread <= config_.most_accel_spread;
  }
  if (still) value_ = {mean_[0], mean_[1], mean_[2]};
  began_s_ = -1.0;
  count_ = 0;
  mean_ = {};
  spread_ = {};
}

}  // namespace buzz
