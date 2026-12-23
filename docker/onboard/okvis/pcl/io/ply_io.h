// Stand-in for PCL, see FindPCL.cmake.
#pragma once
#include <pcl/point_types.h>
#include <string>
namespace pcl::io {
template <typename Point>
int savePLYFileASCII(const std::string&, const PointCloud<Point>&) {
  return -1;  // debug output is not supported on the drone
}
}  // namespace pcl::io
