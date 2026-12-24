// Shortest safe path through the drone's own map. A long search is done in small portions, so that the drone
// keeps looking and steering in between.
#pragma once

#include <cstdint>
#include <optional>
#include <queue>
#include <string_view>
#include <vector>

#include "buzz/overview.hpp"
#include "buzz/voxel_map.hpp"

namespace buzz {

struct PlannerConfig {
  int plain_expansions{60000};     // a search that takes longer than this starts again with an overview of the whole map
  int max_expansions{600000};      // keeps the worst case bounded: about 5 s in portions of 2000
  double unknown_cost{2.5};        // flying where nothing has been seen yet costs more: it may be a dead end, or glass
  double crowding_cost{3.0};
  double climb_factor{4.0};        // a metre up or down counts as this many: rather a detour than a hole in the ceiling
  double goal_tolerance_m{0.5};    // a blocked goal moves to the nearest free spot this close
  double heuristic_weight{2.0};    // paths may cost up to this many times the best one, but the search is much quicker
  double overview_weight{1.5};     // the same for a search with an overview
};

enum class PlanResult { kFound, kStartBlocked, kGoalBlocked, kNoPath, kGaveUp };

std::string_view to_string(PlanResult result);

class Planner {
 public:
  explicit Planner(PlannerConfig config = {}) : config_(config) {}

  // How much unseen space costs from now on, compared with space that was seen to be free.
  void set_unknown_cost(double cost) { config_.unknown_cost = cost; }

  void begin(const VoxelMap& map, const Vec3& start, const Vec3& goal);
  // Looks at up to this many more cells, about 1 microsecond each. Returns nothing until the search is over.
  // The map may change in between: the follower stops before anything that turned up on the finished path.
  std::optional<PlanResult> advance(const VoxelMap& map, int expansions, std::vector<Vec3>& path);

  // All at once. On success, path starts at start and ends at the goal, with as few corners as is safe.
  PlanResult plan(const VoxelMap& map, const Vec3& start, const Vec3& goal, std::vector<Vec3>& path);

  int cells_searched() const { return expansions_; }  // in the last search
  bool used_overview() const { return guided_; }

  // What flying a path costs, in the same terms the search uses. Infinite if something is in the way.
  double cost_of(const VoxelMap& map, const std::vector<Vec3>& path) const;

  // The same way with fewer corners, never closer to anything than before.
  std::vector<Vec3> straighten(const VoxelMap& map, const std::vector<Vec3>& path) const;

 private:
  struct Open {
    double estimate;
    Cell cell;
    bool operator<(const Open& other) const { return estimate > other.estimate; }
  };
  double weight(const VoxelMap& map, const Cell& c) const;  // per metre through this cell
  void start_over_with_overview(const VoxelMap& map);
  double at_least(const Cell& c) const;  // estimated cost from here to the goal
  void reach(const VoxelMap& map, const Cell& c, double cost, std::uint8_t via);
  std::vector<Vec3> trace_back(const VoxelMap& map) const;
  // Move a blocked cell to the closest free one. If it must be in sight, nothing solid may lie in between.
  bool nearest_free(const VoxelMap& map, Cell& c, double radius_m, bool in_sight) const;

  PlannerConfig config_;
  Overview overview_;
  bool guided_{false};  // by the overview
  Vec3 start_{}, goal_{};
  Cell from_cell_{}, to_{};
  bool goal_moved_{false};
  std::optional<PlanResult> refused_;  // start or goal blocked, known before searching
  int expansions_{0};
  std::priority_queue<Open> open_;
  std::uint16_t round_{0};
  std::vector<std::uint16_t> seen_;   // round in which a cell was last touched
  std::vector<float> cost_;
  std::vector<std::uint8_t> from_;    // which neighbour the cheapest path came from
};

}  // namespace buzz
