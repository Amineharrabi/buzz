// Decides which depth pictures are worth sending to the station, and makes them small enough for a weak radio link.
// The drone's own map does not depend on this: it uses every picture.
#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "buzz/depth_rays.hpp"
#include "buzz/drift.hpp"
#include "buzz/pose.hpp"

namespace buzz {

struct ScanConfig {
  int width{56};              // pixels sent. The camera's own size must be a multiple of this
  int height{43};
  double moved_m{0.3};        // send again after moving this far,
  double turned_rad{0.26};    // turning this far,
  double waited_s{2.0};       // or after this long
  double soonest_s{0.2};      // but never more often than this
};

// Pixel values: 0 nothing came back, 255 nothing within reach, otherwise times 2 cm along the camera axis.
struct Scan {
  static constexpr std::uint8_t kSilent = 0, kClear = 255;
  static constexpr double kStepM = 0.02;
  std::uint32_t seq{0};       // counts up without gaps
  double time_s{0.0};
  Pose pose{};
  double drift_m{0.0};        // how far the position may have drifted since the previous scan
  std::vector<std::uint8_t> depth;
};

class ScanPicker {
 public:
  explicit ScanPicker(const ScanConfig& config = {}) : config_(config) {}

  // depth as for make_rays, dusty as it found out. Empty if this picture adds too little. Offer every picture, because
  // trust is added up in between: vision may be lost and back before the next scan is due.
  std::optional<Scan> offer(double time_s, const Pose& pose, const DepthCamera& camera, const std::vector<float>& depth, bool dusty, Trust trust);

  // The position has slid away by about this much, on top of what is usual.
  void see_slide(double metres) { drift_.slide(metres); }

 private:
  bool worth_sending(double time_s, const Pose& pose) const;

  ScanConfig config_;
  std::uint32_t next_{0};
  double last_s_{-1e9};
  Pose last_{};
  DriftMeter drift_;
};

}  // namespace buzz
