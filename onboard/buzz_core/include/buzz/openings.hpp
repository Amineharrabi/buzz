// Doorways and windows. A depth camera sees glass only when it looks at it almost straight on, so the drone
// crosses every narrow opening at a right angle, facing it. Then a pane shows up before the drone reaches it.
#pragma once

#include <optional>
#include <vector>

#include "buzz/voxel_map.hpp"

namespace buzz {

struct Opening {
  Vec3 centre{};
  Vec3 normal{};  // horizontal unit vector through the opening
  double width{0.0};
};

// The opening around this point, if it is one: solid on two opposite sides, and wider in front and behind.
std::optional<Opening> opening_at(const VoxelMap& map, const Vec3& p);

// The same path, but crossing its openings at a right angle wherever there is room for that.
std::vector<Vec3> square_up(const VoxelMap& map, std::vector<Vec3> path);

}  // namespace buzz
