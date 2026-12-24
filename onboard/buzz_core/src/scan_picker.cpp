#include "buzz/scan_picker.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace buzz {
namespace {

// Several camera pixels become one. Of an edge, the nearer side counts: averaging both would invent a surface between them.
std::uint8_t shrink(const std::vector<float>& block, double max_range) {
  if (block.empty()) return Scan::kSilent;
  const float nearest = *std::min_element(block.begin(), block.end());
  double sum = 0.0;
  int count = 0;
  for (const float d : block) {
    if (d > 1.1F * nearest) continue;
    sum += d;
    ++count;
  }
  const double mean = sum / count;
  if (mean > max_range) return Scan::kClear;
  return static_cast<std::uint8_t>(std::clamp(std::lround(mean / Scan::kStepM), 1L, 254L));
}

double angle_between(const Quaternion& a, const Quaternion& b) {
  return 2.0 * std::acos(std::min(1.0, std::abs(a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z)));
}

}  // namespace

bool ScanPicker::worth_sending(double time_s, const Pose& pose) const {
  const double waited = time_s - last_s_;
  if (waited < config_.soonest_s) return false;
  return waited >= config_.waited_s || norm(pose.position - last_.position) >= config_.moved_m ||
         angle_between(pose.attitude, last_.attitude) >= config_.turned_rad;
}

std::optional<Scan> ScanPicker::offer(double time_s, const Pose& pose, const DepthCamera& camera, const std::vector<float>& depth, bool dusty,
                                      Trust trust) {
  const int block = camera.width / config_.width;
  if (block < 1 || block * config_.width != camera.width || block * config_.height != camera.height ||
      depth.size() != static_cast<std::size_t>(camera.width) * static_cast<std::size_t>(camera.height)) {
    throw std::invalid_argument("the depth picture does not divide into scan pixels");
  }
  drift_.move(pose.position, trust);
  if (!worth_sending(time_s, pose)) return std::nullopt;
  Scan out{next_++, time_s, pose, drift_.take(), {}};
  out.depth.reserve(static_cast<std::size_t>(config_.width) * static_cast<std::size_t>(config_.height));
  std::vector<float> values;
  for (int row = 0; row < camera.height; row += block) {
    for (int col = 0; col < camera.width; col += block) {
      values.clear();
      for (int r = row; r < row + block; ++r) {
        for (int c = col; c < col + block; ++c) {
          const float d = depth[static_cast<std::size_t>(r) * static_cast<std::size_t>(camera.width) + static_cast<std::size_t>(c)];
          if (d > 0.0F && !std::isnan(d) && !(dusty && lone_echo(camera, depth, r, c))) values.push_back(d);
        }
      }
      out.depth.push_back(shrink(values, camera.max_range));
    }
  }
  last_s_ = time_s;
  last_ = pose;
  return out;
}

}  // namespace buzz
