// Turns a depth picture into rays for the map, and throws out false echoes from dust.
#pragma once

#include <vector>

#include "buzz/pose.hpp"
#include "buzz/voxel_map.hpp"

namespace buzz {

struct DepthCamera {
  int width{112};
  int height{86};
  double hfov{1.85};         // radians
  double max_range{5.0};     // metres
  Vec3 mount{0.05, 0.0, 0.01};
  int stride{2};             // use every n-th pixel in both directions
};

struct DepthRays {
  Vec3 origin{};
  std::vector<VoxelMap::Ray> rays;
  double lost_share{0.0};    // pixels without any return
  double echo_share{0.0};    // pixels rejected as dust
  bool dusty{false};         // too many lone echoes for clear air
};

// Dust echoes are lone close pixels. Real surfaces have neighbours at a similar distance, but a thin wire may not.
bool lone_echo(const DepthCamera& camera, const std::vector<float>& depth, int row, int col);

// depth holds distances along the camera axis in metres, row by row, NaN where nothing came back.
DepthRays make_rays(const DepthCamera& camera, const std::vector<float>& depth, const Pose& drone);

}  // namespace buzz
