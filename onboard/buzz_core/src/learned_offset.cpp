#include "buzz/learned_offset.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace buzz {

void LearnedOffset::add(double time_s, const std::array<double, 3>& offset, bool matched_enough) {
  if (began_s_ < 0.0) began_s_ = last_s_ = time_s;
  const double dt = std::max(0.0, time_s - last_s_);
  last_s_ = time_s;
  const bool believable = std::all_of(offset.begin(), offset.end(), [this](double v) { return std::abs(v) <= config_.most; });  // false for NaN
  if (!matched_enough || !believable || time_s - began_s_ < config_.settle_s) return;
  if (!value_) value_ = offset;
  const double share = std::min(1.0, dt / config_.smooth_s);
  for (std::size_t i = 0; i < offset.size(); ++i) (*value_)[i] += share * (offset[i] - (*value_)[i]);
}

}  // namespace buzz
