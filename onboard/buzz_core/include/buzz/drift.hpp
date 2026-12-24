// How far the position estimate may be off after flying some way. Measured in flights of the full simulator, see D50.
#pragma once

#include <cmath>
#include <optional>
#include <utility>

#include "buzz/frames.hpp"
#include "buzz/tracking_monitor.hpp"

namespace buzz {

// Typical error per square root of a metre flown.
struct DriftModel {
  double level;
  double height;
  double turn;  // radians
};

constexpr DriftModel drift_of(Trust trust) {
  switch (trust) {
    case Trust::kGood: return {0.026, 0.015, 0.004};
    case Trust::kShaky: return {0.06, 0.03, 0.004};
    default: return {0.25, 0.08, 0.004};
  }
}

// Adds up the typical level error along the way.
class DriftMeter {
 public:
  void move(const Vec3& position, Trust trust) {
    if (last_) square_ += drift_of(trust).level * drift_of(trust).level * norm(position - *last_);
    last_ = position;
  }
  // The position slid away by about this much, on top of what is usual.
  void slide(double metres) { square_ += metres * metres; }
  // The error since the last call.
  double take() { return std::sqrt(std::exchange(square_, 0.0)); }

 private:
  std::optional<Vec3> last_;
  double square_{0.0};
};

}  // namespace buzz
