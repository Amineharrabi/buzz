#include "buzz/warm_spots.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace buzz {
namespace {

constexpr double kUnitsPerK = 100.0;  // of a pixel of the thermal picture
constexpr int kMostByte = std::numeric_limits<std::uint8_t>::max();

struct Run {
  int row, col, count;
  double kelvin;
};

std::uint16_t at(const ThermalPicture& picture, int row, int col) {
  return picture.warmth[static_cast<std::size_t>(row) * static_cast<std::size_t>(picture.width) + static_cast<std::size_t>(col)];
}

// The value that this share of the others is below. Changes their order.
std::uint16_t ranked(std::vector<std::uint16_t>& values, double share) {
  const auto nth = values.begin() + static_cast<std::ptrdiff_t>(share * static_cast<double>(values.size() - 1));
  std::nth_element(values.begin(), nth, values.end());
  return *nth;
}

// How warm it is around here. The thermal camera sees so little at once that the surroundings of a thing are the whole picture. An average
// would follow the thing itself. So would the median as soon as the thing fills half of the picture, and a reference from the
// neighbourhood of a pixel even earlier. With 40% instead of 50%, something warm may fill up to 60% of the picture and something cold, like
// a window in winter, up to 40%. Beyond that one picture cannot tell a warm thing in a cold room from a cold thing in a warm one.
// In a picture that is warm all over, the surroundings are just as warm, so nothing stands out.
std::uint16_t surroundings(const ThermalPicture& picture, const WarmConfig& config) {
  std::vector<std::uint16_t> some;
  for (int row = config.grid / 2; row < picture.height; row += config.grid) {
    for (int col = config.grid / 2; col < picture.width; col += config.grid) some.push_back(at(picture, row, col));
  }
  return ranked(some, config.colder_share);
}

// Looks up directions in the thermal picture. One pixel of a scan covers 3 or 4 of its pixels in both directions.
class Lookup {
 public:
  Lookup(const ThermalPicture& picture, const ThermalCamera& camera, double scan_focal)
      : picture_(picture), focal_(camera.width / 2.0 / std::tan(camera.hfov / 2.0)), half_(focal_ / scan_focal / 2.0) {}

  // The median of the pixels in this direction, or 0 outside the picture. An average would spread the rim of an ember to pixels
  // beside it, and their depth is that of the wall behind.
  std::uint16_t warmth(const Vec3& ray) {
    const double col = picture_.width / 2.0 - 0.5 - focal_ * ray.y / ray.x, row = picture_.height / 2.0 - 0.5 - focal_ * ray.z / ray.x;
    const bool inside = ray.x > 0.0 && col >= -0.5 && col < picture_.width - 0.5 && row >= -0.5 && row < picture_.height - 0.5;
    if (!inside) return 0;
    block_.clear();
    for (int r = first(row - half_); r <= last(row + half_, picture_.height); ++r) {
      for (int c = first(col - half_); c <= last(col + half_, picture_.width); ++c) block_.push_back(at(picture_, r, c));
    }
    return block_.empty() ? std::uint16_t{0} : ranked(block_, 0.5);
  }

 private:
  static int first(double from) { return std::max(0, static_cast<int>(std::ceil(from))); }
  static int last(double to, int size) { return std::min(size - 1, static_cast<int>(std::floor(to))); }

  const ThermalPicture& picture_;
  double focal_;  // in pixels
  double half_;   // of a pixel of the scan, in pixels of the picture
  std::vector<std::uint16_t> block_;
};

void keep_warmest(std::vector<Run>& runs, int most) {
  if (runs.size() <= static_cast<std::size_t>(most)) return;
  std::stable_sort(runs.begin(), runs.end(), [](const Run& a, const Run& b) { return a.kelvin > b.kelvin; });
  runs.resize(static_cast<std::size_t>(most));
  std::sort(runs.begin(), runs.end(), [](const Run& a, const Run& b) { return a.row != b.row ? a.row < b.row : a.col < b.col; });
}

std::vector<std::uint8_t> to_bytes(const std::vector<Run>& runs) {
  std::vector<std::uint8_t> out;
  out.reserve(4 * runs.size());
  for (const Run& run : runs) {
    const int kelvin = static_cast<int>(std::lround(std::min<double>(run.kelvin, kMostByte)));
    for (const int value : {run.row, run.col, run.count, kelvin}) out.push_back(static_cast<std::uint8_t>(value));
  }
  return out;
}

}  // namespace

WarmSpots::WarmSpots(const WarmConfig& config, const ScanConfig& scan) : config_(config), scan_(scan) {
  if (scan.width > kMostByte || scan.height > kMostByte) throw std::invalid_argument("rows and columns of the scan do not fit into a byte");
}

bool WarmSpots::belongs(const ThermalPicture& picture, const Scan& scan) const {
  const ThermalCamera& camera = config_.camera;
  return picture.width == camera.width && picture.height == camera.height &&
         picture.warmth.size() == static_cast<std::size_t>(camera.width) * static_cast<std::size_t>(camera.height) &&
         std::abs(scan.time_s - picture.time_s) <= config_.most_apart_s;
}

// Whether everything in this pixel of the scan is about equally far away. Where nothing came back, nobody knows.
bool WarmSpots::one_surface(const std::vector<float>& depth, const DepthCamera& camera, int row, int col) const {
  if (depth.size() != static_cast<std::size_t>(camera.width) * static_cast<std::size_t>(camera.height)) return true;
  const int block = camera.width / scan_.width;
  double nearest = std::numeric_limits<double>::infinity(), farthest = 0.0;
  for (int r = row * block; r < (row + 1) * block; ++r) {
    for (int c = col * block; c < (col + 1) * block; ++c) {
      const double d = depth[static_cast<std::size_t>(r) * static_cast<std::size_t>(camera.width) + static_cast<std::size_t>(c)];
      if (!(d > 0.0)) continue;
      nearest = std::min(nearest, d);
      farthest = std::max(farthest, d);
    }
  }
  return !std::isfinite(nearest) || farthest - nearest <= config_.one_surface_m;
}

std::vector<std::uint8_t> WarmSpots::find(const ThermalPicture& picture, const Scan& scan, const DepthCamera& camera, const std::vector<float>& depth) const {
  if (!belongs(picture, scan)) return {};
  const int around = surroundings(picture, config_);
  const double focal = scan_.width / 2.0 / std::tan(camera.hfov / 2.0);
  Lookup lookup(picture, config_.camera, focal);
  // The drone turns by up to 0.13 rad between two thermal pictures. That is 3 pixels of a scan, and there the depth may be a different one.
  const Quaternion& then = picture.attitude;
  const Quaternion turned = multiply({then.w, -then.x, -then.y, -then.z}, scan.pose.attitude);
  std::vector<Run> runs;
  for (int row = 0; row < scan_.height; ++row) {
    for (int col = 0; col < scan_.width; ++col) {
      const Vec3 ray{1.0, (scan_.width / 2.0 - 0.5 - col) / focal, (scan_.height / 2.0 - 0.5 - row) / focal};
      const double kelvin = (lookup.warmth(rotate(turned, ray)) - around) / kUnitsPerK;
      if (kelvin <= config_.stands_out_k || !one_surface(depth, camera, row, col)) continue;
      const bool goes_on = !runs.empty() && runs.back().row == row && runs.back().col + runs.back().count == col;
      if (!goes_on) runs.push_back({row, col, 0, 0.0});
      ++runs.back().count;
      runs.back().kelvin = std::max(runs.back().kelvin, kelvin);
    }
  }
  keep_warmest(runs, config_.most_runs);
  return to_bytes(runs);
}

}  // namespace buzz
