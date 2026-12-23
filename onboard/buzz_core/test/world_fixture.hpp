// Small made-up rooms for the map and planner tests.
#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "buzz/voxel_map.hpp"

namespace buzz::testing {

struct Box {
  Vec3 low, high;
};

// Distance along a ray to a box, or infinity.
inline double hit_distance(const Box& box, const Vec3& origin, const Vec3& dir) {
  double near = 0.0, far = INFINITY;
  const double o[3]{origin.x, origin.y, origin.z}, d[3]{dir.x, dir.y, dir.z};
  const double lo[3]{box.low.x, box.low.y, box.low.z}, hi[3]{box.high.x, box.high.y, box.high.z};
  for (int i = 0; i < 3; ++i) {
    if (std::abs(d[i]) < 1e-12) {
      if (o[i] < lo[i] || o[i] > hi[i]) return INFINITY;
      continue;
    }
    const double a = (lo[i] - o[i]) / d[i], b = (hi[i] - o[i]) / d[i];
    near = std::max(near, std::min(a, b));
    far = std::min(far, std::max(a, b));
  }
  return near <= far ? near : INFINITY;
}

// Looks in every direction from a point, like a depth camera turned all the way round.
inline void look_around(VoxelMap& map, const std::vector<Box>& boxes, const Vec3& eye, double range = 5.0) {
  std::vector<VoxelMap::Ray> rays;
  constexpr double kPi = 3.14159265358979;
  for (double pitch = -1.5; pitch <= 1.5; pitch += 0.02) {
    for (double yaw = -kPi; yaw < kPi; yaw += 0.02) {
      const Vec3 dir{std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw), std::sin(pitch)};
      double d = INFINITY;
      for (const Box& box : boxes) d = std::min(d, hit_distance(box, eye, dir));
      const double end = std::min(d, range);
      rays.push_back({eye + Vec3{dir.x * end, dir.y * end, dir.z * end}, d <= range});
    }
  }
  map.insert(eye, rays);
}

// An 8 x 6 x 2.6 m room, split at x=0 by a wall with a door 0.9 m wide centred on y=1.5.
inline std::vector<Box> two_rooms() {
  return {{{-4, -3, -0.2}, {4, 3, 0}},      {{-4, -3, 2.6}, {4, 3, 2.8}},     {{-4.2, -3, 0}, {-4, 3, 2.6}},
          {{4, -3, 0}, {4.2, 3, 2.6}},      {{-4, -3.2, 0}, {4, -3, 2.6}},    {{-4, 3, 0}, {4, 3.2, 2.6}},
          {{-0.1, -3, 0}, {0.1, 1.05, 2.6}}, {{-0.1, 1.95, 0}, {0.1, 3, 2.6}}, {{-0.1, 1.05, 2.1}, {0.1, 1.95, 2.6}}};
}

}  // namespace buzz::testing
