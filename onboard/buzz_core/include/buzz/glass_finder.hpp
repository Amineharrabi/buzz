// Recognises glass in a depth picture. A pane sends light back only where the camera looks at it almost straight
// on, so it shows up as a small flat spot at exactly that place, with the room behind visible all around it.
#pragma once

#include <vector>

#include "buzz/voxel_map.hpp"

namespace buzz {

struct Pane {
  Vec3 foot{};    // the point of the pane closest to the camera
  Vec3 normal{};  // horizontal unit vector from the camera to the pane
};

// Upright panes in one picture.
std::vector<Pane> find_panes(const Vec3& eye, const std::vector<VoxelMap::Ray>& rays);

// Believes a pane only after several pictures showed it in the same plane.
class GlassFinder {
 public:
  // Returns panes that were just confirmed.
  std::vector<Pane> update(const Vec3& eye, const std::vector<VoxelMap::Ray>& rays);

 private:
  struct Suspect {
    Pane pane;
    int sightings{1};
    int age{0};  // pictures since the last sighting
  };
  std::vector<Suspect> suspects_;
};

}  // namespace buzz
