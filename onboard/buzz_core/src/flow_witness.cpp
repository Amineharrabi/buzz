#include "buzz/flow_witness.hpp"

#include <algorithm>
#include <cmath>

namespace buzz {
namespace {

constexpr double kKeepS = 4.0;
constexpr double kMaxGapS = 0.15;
constexpr double kMinRangeM = 0.08;  // closer to the floor the picture is out of focus
constexpr int kMinQuality = 20;

}  // namespace

void FlowWitness::on_range(double time_s, double metres) {
  range_m_ = std::isfinite(metres) ? metres : 0.0;
  range_time_s_ = time_s;
}

double FlowWitness::height(double time_s) const { return std::abs(time_s - range_time_s_) < 0.5 ? range_m_ : 0.0; }

void FlowWitness::on_flow(const FlowReading& r) {
  const bool seen = r.quality >= kMinQuality && r.period_s > 0.0 && range_m_ > kMinRangeM && std::abs(r.time_s - range_time_s_) < kMaxGapS;
  if (!seen || (!track_.empty() && (r.time_s <= track_.back().time_s || r.time_s - track_.back().time_s > kMaxGapS))) track_.clear();
  if (!seen) return;
  if (track_.empty()) {
    track_.push_back({r.time_s, 0.0, 0.0, 0.0});
    return;
  }
  // The gyro removes the part of the flow that comes from tilting. The rest is speed divided by height.
  const double forward = (r.flow_y - r.turn_y) * range_m_, left = (r.flow_x - r.turn_x) * range_m_;
  const Entry& last = track_.back();
  const double heading = last.heading - r.turn_z, c = std::cos(heading), s = std::sin(heading);
  track_.push_back({r.time_s, last.x + c * forward - s * left, last.y + s * forward + c * left, heading});
  while (track_.front().time_s < r.time_s - kKeepS) track_.pop_front();
}

const FlowWitness::Entry* FlowWitness::near(double time_s) const {
  const auto after = std::lower_bound(track_.begin(), track_.end(), time_s, [](const Entry& e, double t) { return e.time_s < t; });
  const Entry* best = nullptr;
  if (after != track_.end()) best = &*after;
  if (after != track_.begin() && (best == nullptr || time_s - std::prev(after)->time_s < best->time_s - time_s)) best = &*std::prev(after);
  return best != nullptr && std::abs(best->time_s - time_s) < kMaxGapS ? best : nullptr;
}

std::optional<Vec3> FlowWitness::moved(double from_s, double to_s) const {
  const Entry *a = near(from_s), *b = near(to_s);
  if (a == nullptr || b == nullptr) return std::nullopt;
  const double dx = b->x - a->x, dy = b->y - a->y, c = std::cos(b->heading), s = std::sin(b->heading);
  return Vec3{c * dx + s * dy, -s * dx + c * dy, 0.0};
}

}  // namespace buzz
