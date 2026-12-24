#include "buzz/energy.hpp"

#include <algorithm>
#include <cmath>

namespace buzz {

void EnergyModel::measure(double time_s, double power_w, double charge) {
  if (!std::isfinite(power_w) || !std::isfinite(charge)) return;
  const double dt = measured_s_ < 0.0 ? 0.0 : std::max(0.0, time_s - measured_s_);
  if (flying_) {
    if (power_w_ <= 0.0) power_w_ = config_.assumed_power_w;
    power_w_ += (std::max(0.0, power_w) - power_w_) * std::min(1.0, dt / config_.settle_s);
  }
  charge_ = std::clamp(charge, 0.0, 1.0);
  measured_s_ = time_s;
}

void EnergyModel::take_off(double now_s) {
  flying_ = true;
  if (measured_s_ < 0.0) measured_s_ = now_s;
}

// Never much less than the assumed power: a drone that sinks for a moment uses little, but the way home will not be like that.
double EnergyModel::power_w() const { return std::max(power_w_, 0.85 * config_.assumed_power_w); }

double EnergyModel::charge(double now_s) const {
  const double silent = flying_ && measured_s_ >= 0.0 ? std::max(0.0, now_s - measured_s_) : 0.0;
  return charge_ - silent * power_w() / config_.capacity_j;
}

double EnergyModel::usable_j(double now_s) const { return (charge(now_s) - config_.gauge_error - config_.floor_share) * config_.capacity_j; }

double EnergyModel::needed_j(double metres_home) const {
  return config_.safety * power_w() * (config_.fixed_s + config_.pace_s_per_m * std::max(0.0, metres_home));
}

double EnergyModel::seconds_left(double now_s, double metres_home) const {
  return std::max(0.0, usable_j(now_s) - needed_j(metres_home)) / power_w();
}

}  // namespace buzz
