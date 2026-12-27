// Remembers the gyro offset that vision has worked out in flight, for the next estimator. One that starts in a poor view without it can settle on
// an offset that is thirty times too large, and then the heading turns away by a degree every second (docs/decisions.md D80).
#pragma once

#include <array>
#include <optional>

namespace buzz {

struct LearnedOffsetConfig {
  double settle_s{5.0};       // an estimator needs so long to make up its mind
  double smooth_s{5.0};       // averaged over about this time
  double most{0.015};         // rad/s. No calibrated sensor is further off, so such an estimator is wrong
};

class LearnedOffset {
 public:
  explicit LearnedOffset(const LearnedOffsetConfig& config = {}) : config_(config) {}

  // A new estimator has started. What the ones before it have learned stays.
  void restart() { began_s_ = -1.0; }

  // Feed every estimate. Only those with enough matches count.
  void add(double time_s, const std::array<double, 3>& offset, bool matched_enough);

  // In rad/s, empty as long as no estimator has lasted long enough.
  const std::optional<std::array<double, 3>>& value() const { return value_; }

 private:
  LearnedOffsetConfig config_;
  double began_s_{-1.0};
  double last_s_{0.0};
  std::optional<std::array<double, 3>> value_;
};

}  // namespace buzz
