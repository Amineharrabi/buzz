// Breadcrumbs from the takeoff point to the drone. Following them backwards is the way home that needs no map.
#pragma once

#include <vector>

#include "buzz/frames.hpp"

namespace buzz {

class Trail {
 public:
  explicit Trail(double spacing_m = 0.2, double loop_m = 0.25) : spacing_m_(spacing_m), loop_m_(loop_m) {}

  // Record where the drone is. trusted=false marks a place where its position was unreliable.
  void add(const Vec3& position, bool trusted = true);

  // From the newest crumb back to the first one.
  std::vector<Vec3> way_home() const;

  // From here back to the newest crumb at least margin_m before tracking became unreliable.
  std::vector<Vec3> way_to_trusted(double margin_m) const;

  // Forget the crumbs that were just flown back over.
  void rewind_to(const Vec3& position);

  std::size_t size() const { return crumbs_.size(); }
  double length() const;

 private:
  struct Crumb {
    Vec3 position{};
    bool trusted{true};
  };
  double spacing_m_;
  double loop_m_;  // coming back this close to an older crumb cuts off the loop in between
  std::vector<Crumb> crumbs_;
};

}  // namespace buzz
