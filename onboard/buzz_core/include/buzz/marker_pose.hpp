// From the AprilTag library's idea of where a marker is to ours.
#pragma once

#include <array>

#include "buzz/pose.hpp"

namespace buzz {

// One of the two cameras. They look along the nose, side by side. Values of config/airframes/buzz_100.toml.
struct MarkerCamera {
  double focal_px{343.4964};
  double middle_u{319.5};
  double middle_v{199.5};
  double forward_m{0.05};     // in front of the drone's centre
  double half_base_m{0.025};  // to the left or right of it
};

// The library: camera with x right, y down, z ahead, and a marker with x to the reader's right, y down and z away from the reader. turn is
// a rotation matrix row by row, marker to camera.
// The result: body with x along the nose, y left, z up, and a marker with x out of its front, towards the reader, and z up.
Pose marker_in_body(const std::array<double, 9>& turn, const Vec3& place, const MarkerCamera& camera, bool left);

}  // namespace buzz
