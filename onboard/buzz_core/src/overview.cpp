#include "buzz/overview.hpp"

#include <algorithm>
#include <limits>

namespace buzz {

void Overview::begin(const VoxelMap& map, const Cell& start, const Cell& goal, OverviewCosts costs) {
  costs_ = costs;
  const Cell size = map.shape();
  shape_ = {(size.x + kSide - 1) / kSide, (size.y + kSide - 1) / kSide, (size.z + kSide - 1) / kSide};
  cost_.assign(static_cast<std::size_t>(shape_.x) * static_cast<std::size_t>(shape_.y) * static_cast<std::size_t>(shape_.z),
               std::numeric_limits<float>::infinity());
  start_ = block_of(start);
  done_ = reaches_start_ = false;
  furthest_ = 0.0F;
  open_ = {};
  cost_[index(block_of(goal))] = 0.0F;
  open_.push({0.0F, block_of(goal)});
}

double Overview::step_cost(const VoxelMap& map, const Cell& block, int axis, int way) const {
  double best = std::numeric_limits<double>::infinity();
  for (int a = 0; a < kSide; ++a) {
    for (int b = 0; b < kSide; ++b) {
      const int edge = way > 0 ? kSide - 1 : 0;
      Cell here{block.x * kSide, block.y * kSide, block.z * kSide};
      if (axis == 0) here = {here.x + edge, here.y + a, here.z + b};
      else if (axis == 1) here = {here.x + a, here.y + edge, here.z + b};
      else here = {here.x + a, here.y + b, here.z + edge};
      Cell there = here;
      (axis == 0 ? there.x : axis == 1 ? there.y : there.z) += way;
      if (map.blocked(here) || map.blocked(there)) continue;
      best = std::min(best, (map.known(there) ? 1.0 : costs_.unknown) + costs_.crowding * map.crowding(there));
    }
  }
  return best * (axis == 2 ? costs_.climb : 1.0);
}

int Overview::advance(const VoxelMap& map, int blocks) {
  int used = 0;
  while (!done_ && used < blocks) {
    if (open_.empty()) {
      done_ = true;
      break;
    }
    const Open now = open_.top();
    open_.pop();
    if (now.cost > cost_[index(now.block)]) continue;  // outdated entry
    ++used;
    furthest_ = now.cost;
    if (now.block == start_) {
      done_ = reaches_start_ = true;
      break;
    }
    for (int axis = 0; axis < 3; ++axis) {
      for (const int way : {-1, 1}) {
        Cell next = now.block;
        (axis == 0 ? next.x : axis == 1 ? next.y : next.z) += way;
        if (next.x < 0 || next.y < 0 || next.z < 0 || next.x >= shape_.x || next.y >= shape_.y || next.z >= shape_.z) continue;
        const auto total = static_cast<float>(now.cost + kSide * step_cost(map, now.block, axis, way));
        float& known = cost_[index(next)];
        if (total >= known) continue;
        known = total;
        open_.push({total, next});
      }
    }
  }
  return used;
}

double Overview::cost(const Cell& voxel) const { return std::min(cost_[index(block_of(voxel))], furthest_); }

}  // namespace buzz
