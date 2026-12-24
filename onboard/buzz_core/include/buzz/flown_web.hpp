// The places the drone has flown through, and which of them lead to each other: the graph it goes home by.
// Places that are close and in sight of each other are joined, so detours on the way out do not count on the way back.
#pragma once

#include <limits>
#include <vector>

#include "buzz/frames.hpp"
#include "buzz/voxel_map.hpp"

namespace buzz {

class FlownWeb {
 public:
  explicit FlownWeb(double spacing_m = 0.3, double reach_m = 1.0) : spacing_m_(spacing_m), reach_m_(reach_m) {}

  // Record where the drone is. The first place is home.
  void add(const Vec3& place, const VoxelMap& map);

  // Along the shortest way from where the drone is, infinite if everything that leads there is closed.
  double way_home_m() const;
  // That way, from the drone to home. Empty if there is none.
  std::vector<Vec3> way_home() const;

  // Something blocks the way here. Returns true if there still is another way home.
  bool close(const Vec3& place, double radius_m);
  void reopen();

  std::size_t size() const { return knots_.size(); }

 private:
  static constexpr double kNoWay = std::numeric_limits<double>::infinity();
  struct Knot {
    Vec3 place{};
    double way_m{kNoWay};
    std::size_t next{0};               // towards home
    std::vector<std::size_t> joined{};
  };
  struct Closed {
    Vec3 place{};
    double radius_m{0.0};
  };
  bool open(const Vec3& a, const Vec3& b) const;
  void shorten_from(std::size_t first);
  void recount();

  double spacing_m_;
  double reach_m_;
  Vec3 here_{};
  std::size_t at_{0};  // the knot the drone's own way home begins with
  std::vector<Knot> knots_;
  std::vector<Closed> closed_;
};

}  // namespace buzz
