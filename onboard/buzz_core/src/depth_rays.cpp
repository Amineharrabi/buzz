#include "buzz/depth_rays.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace buzz {
namespace {

// At this distance even dark surfaces answer, so no answer means there is nothing. Without this, false echoes
// would pile up wherever the drone looks into the open, because nothing would ever clear them.
constexpr double kEmptyUpTo = 1.5;

}  // namespace

bool lone_echo(const DepthCamera& camera, const std::vector<float>& depth, int row, int col) {
  const auto at = [&](int r, int c) {
    return depth[static_cast<std::size_t>(r) * static_cast<std::size_t>(camera.width) + static_cast<std::size_t>(c)];
  };
  const float d = at(row, col);
  if (!(d < 1.7F)) return false;
  int same = 0;
  for (int r = std::max(0, row - 1); r <= std::min(camera.height - 1, row + 1); ++r) {
    for (int c = std::max(0, col - 1); c <= std::min(camera.width - 1, col + 1); ++c) {
      if ((r != row || c != col) && std::abs(at(r, c) - d) < 0.05F + 0.05F * d) ++same;
    }
  }
  return same < 3;
}

DepthRays make_rays(const DepthCamera& camera, const std::vector<float>& depth, const Pose& drone) {
  if (depth.size() != static_cast<std::size_t>(camera.width) * static_cast<std::size_t>(camera.height)) {
    throw std::invalid_argument("depth picture has the wrong size");
  }
  const Quaternion& attitude = drone.attitude;
  const auto at = [&](int row, int col) {
    return depth[static_cast<std::size_t>(row) * static_cast<std::size_t>(camera.width) + static_cast<std::size_t>(col)];
  };
  struct Pixel {
    int row, col;
    float depth;
    bool alone;
  };
  std::vector<Pixel> pixels, silent;
  int total = 0, lost = 0, alone = 0;
  for (int row = camera.stride / 2; row < camera.height; row += camera.stride) {
    for (int col = camera.stride / 2; col < camera.width; col += camera.stride) {
      ++total;
      const float d = at(row, col);
      if (!std::isfinite(d) || d <= 0.0F) {
        ++lost;
        silent.push_back({row, col, 1.0F, false});
        continue;
      }
      const bool lone = lone_echo(camera, depth, row, col);
      alone += lone ? 1 : 0;
      pixels.push_back({row, col, d, lone});
    }
  }
  DepthRays out;
  out.lost_share = static_cast<double>(lost) / total;
  // In clear air a lone pixel is probably a wire, so it stays. Many lone pixels mean dust.
  const bool dusty = out.dusty = alone > 0.03 * total;
  out.origin = drone.position + rotate(attitude, camera.mount);
  const double focal = camera.width / 2.0 / std::tan(camera.hfov / 2.0);
  const auto direction = [&](const Pixel& p) {
    return Vec3{p.depth, p.depth * (camera.width / 2.0 - 0.5 - p.col) / focal, p.depth * (camera.height / 2.0 - 0.5 - p.row) / focal};
  };
  for (const Pixel& p : silent) {
    const Vec3 ray = direction(p);
    const double f = kEmptyUpTo / norm(ray);
    out.rays.push_back({out.origin + rotate(attitude, {ray.x * f, ray.y * f, ray.z * f}), false, true});
  }
  int echoes = 0;
  for (const Pixel& p : pixels) {
    if (dusty && p.alone) {
      ++echoes;
      continue;
    }
    const Vec3 ray = direction(p);
    const double range = norm(ray);
    if (range > camera.max_range) {
      const double f = camera.max_range / range;
      out.rays.push_back({out.origin + rotate(attitude, {ray.x * f, ray.y * f, ray.z * f}), false});
    } else {
      out.rays.push_back({out.origin + rotate(attitude, ray), true});
    }
  }
  out.echo_share = static_cast<double>(echoes) / total;
  return out;
}

}  // namespace buzz
