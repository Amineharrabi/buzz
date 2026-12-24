#include "buzz/planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "buzz/openings.hpp"

namespace buzz {
namespace {

struct Move {
  Cell step;
  int level_steps, height_steps;  // 0, 1 or 2 and 0 or 1
};

const std::vector<Move>& moves() {
  static const std::vector<Move> all = [] {
    std::vector<Move> m;
    for (int x = -1; x <= 1; ++x) {
      for (int y = -1; y <= 1; ++y) {
        for (int z = -1; z <= 1; ++z) {
          if (x || y || z) m.push_back({{x, y, z}, x * x + y * y, z * z});
        }
      }
    }
    return m;
  }();
  return all;
}

double distance(const Cell& a, const Cell& b) {
  return std::sqrt(static_cast<double>((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z)));
}

// A diagonal step is only safe if the cells it squeezes between are free too.
bool cuts_corner(const VoxelMap& map, const Cell& c, const Cell& step) {
  const int axes = (step.x != 0) + (step.y != 0) + (step.z != 0);
  if (axes < 2) return false;
  if (step.x != 0 && map.blocked({c.x + step.x, c.y, c.z})) return true;
  if (step.y != 0 && map.blocked({c.x, c.y + step.y, c.z})) return true;
  if (step.z != 0 && map.blocked({c.x, c.y, c.z + step.z})) return true;
  if (axes < 3) return false;
  return map.blocked({c.x + step.x, c.y + step.y, c.z}) || map.blocked({c.x + step.x, c.y, c.z + step.z}) ||
         map.blocked({c.x, c.y + step.y, c.z + step.z});
}

constexpr std::uint8_t kStart = 255;  // instead of a move, marks the first cell

}  // namespace

std::string_view to_string(PlanResult result) {
  switch (result) {
    case PlanResult::kFound: return "found";
    case PlanResult::kStartBlocked: return "start_blocked";
    case PlanResult::kGoalBlocked: return "goal_blocked";
    case PlanResult::kNoPath: return "no_path";
    case PlanResult::kGaveUp: return "gave_up";
  }
  return "unknown";
}

bool Planner::nearest_free(const VoxelMap& map, Cell& c, double radius_m, bool in_sight) const {
  if (!map.blocked(c)) return true;
  const int r = static_cast<int>(std::ceil(radius_m / map.voxel()));
  Cell best{};
  double best_distance = radius_m / map.voxel() + 1e-9;
  bool found = false;
  for (int x = -r; x <= r; ++x) {
    for (int y = -r; y <= r; ++y) {
      for (int z = -r; z <= r; ++z) {
        const Cell n{c.x + x, c.y + y, c.z + z};
        const double d = distance(n, c);
        if (d <= best_distance && !map.blocked(n) && (!in_sight || !map.solid_between(c, n))) {
          best = n;
          best_distance = d;
          found = true;
        }
      }
    }
  }
  if (found) c = best;
  return found;
}

std::vector<Vec3> Planner::straighten(const VoxelMap& map, const std::vector<Vec3>& path) const {
  if (path.size() < 3) return path;
  const auto worst = [&](const Vec3& a, const Vec3& b) {
    const int n = std::max(1, static_cast<int>(std::ceil(norm(b - a) / map.voxel())));
    double most = 0.0;
    for (int i = 0; i <= n; ++i) {
      const double t = static_cast<double>(i) / n;
      most = std::max(most, map.crowding(map.cell({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.z + t * (b.z - a.z)})));
    }
    return most;
  };
  std::vector<Vec3> out{path.front()};
  std::size_t at = 0;
  while (at + 1 < path.size()) {
    std::size_t next = at + 1;
    double allowed = worst(path[at], path[next]);
    double cost = cost_of(map, {path[at], path[next]});
    for (std::size_t i = at + 2; i < path.size(); ++i) {
      allowed = std::max(allowed, map.crowding(map.cell(path[i])));
      cost += cost_of(map, {path[i - 1], path[i]});
      // Only cut a corner if that neither brings the drone closer to anything than the original path did, nor
      // leads through unseen space or over a height that the search went around.
      if (map.clear_line(path[at], path[i]) && worst(path[at], path[i]) <= allowed + 0.02 &&
          cost_of(map, {path[at], path[i]}) <= 1.02 * cost + 0.05) {
        next = i;
      }
    }
    out.push_back(path[next]);
    at = next;
  }
  return out;
}

double Planner::weight(const VoxelMap& map, const Cell& c) const {
  return (map.known(c) ? 1.0 : config_.unknown_cost) + config_.crowding_cost * map.crowding(c);
}

double Planner::cost_of(const VoxelMap& map, const std::vector<Vec3>& path) const {
  double total = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    // Every cell on the way counts, not only the sampled ones: the follower must never refuse a path that is free here.
    if (!map.clear_line(path[i - 1], path[i])) return std::numeric_limits<double>::infinity();
    const Vec3 leg = path[i] - path[i - 1];
    const int steps = std::max(1, static_cast<int>(std::ceil(norm(leg) / map.voxel())));
    const double length = std::hypot(norm_xy(leg), config_.climb_factor * leg.z) / steps;
    for (int k = 1; k <= steps; ++k) {
      const double t = static_cast<double>(k) / steps;
      total += length * weight(map, map.cell(path[i - 1] + Vec3{t * leg.x, t * leg.y, t * leg.z}));
    }
  }
  return total;
}

// Counts height like the search does. Otherwise the search would look through every other floor first.
double Planner::at_least(const Cell& c) const {
  if (guided_) return config_.overview_weight * overview_.cost(c);
  return config_.heuristic_weight * std::hypot(c.x - to_.x, c.y - to_.y, config_.climb_factor * (c.z - to_.z));
}

void Planner::reach(const VoxelMap& map, const Cell& c, double cost, std::uint8_t via) {
  const std::size_t i = map.index(c);
  if (seen_[i] == round_ && cost_[i] <= cost + 1e-6) return;
  seen_[i] = round_;
  cost_[i] = static_cast<float>(cost);
  from_[i] = via;
  open_.push({cost + at_least(c), c});
}

void Planner::begin(const VoxelMap& map, const Vec3& start, const Vec3& goal) {
  start_ = start;
  goal_ = goal;
  open_ = {};
  expansions_ = 0;
  refused_.reset();
  guided_ = false;
  Cell from = map.cell(start);
  to_ = map.cell(goal);
  goal_moved_ = map.blocked(to_);
  if (!nearest_free(map, from, 0.45, true)) refused_ = PlanResult::kStartBlocked;
  else if (!nearest_free(map, to_, config_.goal_tolerance_m, false)) refused_ = PlanResult::kGoalBlocked;
  if (refused_) return;
  if (seen_.size() != map.cell_count() || round_ == UINT16_MAX) {
    seen_.assign(map.cell_count(), 0);
    cost_.resize(map.cell_count());
    from_.resize(map.cell_count());
    round_ = 0;
  }
  ++round_;
  from_cell_ = from;
  reach(map, from, 0.0, kStart);
}

// The way first leads far away from the goal, or there is none. The overview tells which, and what direction to look in.
void Planner::start_over_with_overview(const VoxelMap& map) {
  guided_ = true;
  overview_.begin(map, from_cell_, to_, {config_.unknown_cost, config_.crowding_cost, config_.climb_factor});
  open_ = {};
  expansions_ = 0;
  if (round_ == UINT16_MAX) {
    seen_.assign(seen_.size(), 0);
    round_ = 0;
  }
  ++round_;
}

std::optional<PlanResult> Planner::advance(const VoxelMap& map, int expansions, std::vector<Vec3>& path) {
  path.clear();
  if (refused_) return refused_;
  if (!guided_ && expansions_ >= config_.plain_expansions) start_over_with_overview(map);
  if (guided_ && !overview_.done()) {
    expansions -= overview_.advance(map, expansions);
    if (!overview_.done()) return std::nullopt;
    if (!overview_.reaches_start()) return PlanResult::kNoPath;
    reach(map, from_cell_, 0.0, kStart);
  }
  std::array<double, 26> length{};  // of each move, in voxels
  for (std::size_t m = 0; m < length.size(); ++m) {
    length[m] = std::sqrt(moves()[m].level_steps + moves()[m].height_steps * config_.climb_factor * config_.climb_factor);
  }
  const int stop = expansions_ + (guided_ ? expansions : std::min(expansions, config_.plain_expansions - expansions_));
  while (!open_.empty()) {
    const Open now = open_.top();
    if (now.cell == to_) {
      path = square_up(map, straighten(map, trace_back(map)));
      return PlanResult::kFound;
    }
    if (expansions_ >= config_.max_expansions) return PlanResult::kGaveUp;
    if (expansions_ >= stop) return std::nullopt;
    open_.pop();
    const double cost = cost_[map.index(now.cell)];
    if (now.estimate > cost + at_least(now.cell) + 1e-3) continue;  // outdated entry
    ++expansions_;
    for (std::size_t m = 0; m < length.size(); ++m) {
      const Cell& step = moves()[m].step;
      const Cell n{now.cell.x + step.x, now.cell.y + step.y, now.cell.z + step.z};
      if (map.blocked(n) || cuts_corner(map, now.cell, step)) continue;
      reach(map, n, cost + length[m] * weight(map, n), static_cast<std::uint8_t>(m));
    }
  }
  return PlanResult::kNoPath;
}

std::vector<Vec3> Planner::trace_back(const VoxelMap& map) const {
  std::vector<Vec3> cells;
  for (Cell c = to_;;) {
    cells.push_back(map.centre(c));
    const std::uint8_t via = from_[map.index(c)];
    if (via == kStart) break;
    const Cell& s = moves()[via].step;
    c = {c.x - s.x, c.y - s.y, c.z - s.z};
  }
  std::reverse(cells.begin(), cells.end());
  // Through the middle of the first cell: a straight line from its edge could clip a blocked neighbour.
  cells.insert(cells.begin(), start_);
  if (!goal_moved_) cells.back() = goal_;
  return cells;
}

PlanResult Planner::plan(const VoxelMap& map, const Vec3& start, const Vec3& goal, std::vector<Vec3>& path) {
  begin(map, start, goal);
  for (;;) {
    if (const auto result = advance(map, config_.max_expansions + 1, path)) return *result;
  }
}

}  // namespace buzz
