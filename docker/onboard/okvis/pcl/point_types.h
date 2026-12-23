// Stand-in for PCL, see FindPCL.cmake.
#pragma once
#include <cstddef>
#include <vector>
namespace pcl {
struct PointXYZ {
  float x = 0.0F, y = 0.0F, z = 0.0F;
};
template <typename Point>
struct PointCloud : std::vector<Point> {
  std::size_t width = 0, height = 0;
  bool is_dense = true;
};
}  // namespace pcl
