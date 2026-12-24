// Rough cost of the way to the goal from everywhere, on blocks of 2 x 2 x 2 voxels. It guides the fine search around
// large detours, which would otherwise have to look at every voxel of a whole building first.
#pragma once

#include <cstdint>
#include <queue>
#include <vector>

#include "buzz/voxel_map.hpp"

namespace buzz {

struct OverviewCosts {
  double unknown{10.0};  // of unseen space, seen space costs 1
  double crowding{3.0};
  double climb{4.0};
};

class Overview {
 public:
  // Start and goal must be free. Works outwards from the goal.
  void begin(const VoxelMap& map, const Cell& start, const Cell& goal, OverviewCosts costs);

  // Looks at up to this many blocks, about 1 microsecond each, and returns how many it used. Finished when done() is true.
  int advance(const VoxelMap& map, int blocks);

  bool done() const { return done_; }
  // Two blocks are joined if the drone fits through anywhere between them. So without a way here there is none at all.
  bool reaches_start() const { return reaches_start_; }

  // From this voxel to the goal, in the planner's terms.
  double cost(const Cell& voxel) const;

 private:
  static constexpr int kSide = 2;  // a bigger block could reach past a slanting wall and join its two sides
  struct Open {
    float cost;
    Cell block;
    bool operator<(const Open& other) const { return cost > other.cost; }
  };
  static Cell block_of(const Cell& voxel) { return {voxel.x / kSide, voxel.y / kSide, voxel.z / kSide}; }
  std::size_t index(const Cell& block) const {
    return (static_cast<std::size_t>(block.x) * static_cast<std::size_t>(shape_.y) + static_cast<std::size_t>(block.y)) *
               static_cast<std::size_t>(shape_.z) + static_cast<std::size_t>(block.z);
  }
  // Cost of moving to the next block along an axis, per voxel. Infinite if they are not joined.
  double step_cost(const VoxelMap& map, const Cell& block, int axis, int way) const;

  OverviewCosts costs_{};
  Cell shape_{}, start_{};
  std::vector<float> cost_;
  std::priority_queue<Open> open_;
  float furthest_{0.0F};  // everything not reached yet costs at least this much
  bool done_{false}, reaches_start_{false};
};

}  // namespace buzz
