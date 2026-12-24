// Moves a reference point along a path. The autopilot chases that point.
// Speed is limited so the drone can always stop within space it has already seen to be free.
#pragma once

#include <vector>

#include "buzz/voxel_map.hpp"

namespace buzz {

struct FollowConfig {
  double max_speed{1.0};       // m/s
  double acceleration{0.8};    // m/s^2
  double braking{1.0};         // m/s^2, used to plan stops
  double creep_speed{0.15};    // into space that has not been seen yet
  double narrow_speed{0.3};    // where there is hardly room
  double look_ahead_m{0.8};    // the nose points at the path this far ahead
  double turn_rate{1.2};       // rad/s
  double turn_first_rad{0.6};  // with the nose this far off the drone waits, with less it slows down
  double max_lag_m{0.35};      // wait if the drone falls this far behind the reference
};

struct Reference {
  Vec3 position{};
  Vec3 velocity{};
  double yaw{0.0};
};

class PathFollower {
 public:
  explicit PathFollower(FollowConfig config = {}) : config_(config) {}

  // Take a new path. It should start at the current reference, so the drone does not jerk.
  void start(std::vector<Vec3> path, double yaw);
  // Stay at one point.
  void hold(const Vec3& point, double yaw);

  // Advance by dt seconds. With a map, obstacles and unseen space ahead slow the reference down.
  Reference update(double dt, const Vec3& drone, double drone_yaw, double speed_limit, const VoxelMap* map, bool turn_to_path = true);

  const Reference& reference() const { return reference_; }
  const std::vector<Vec3>& path() const { return path_; }
  std::vector<Vec3> remaining_path() const;  // from the reference to the end
  double remaining_m() const { return total_ - along_; }
  bool arrived() const { return remaining_m() < 1e-3; }
  // Something seen since planning now blocks the way within this distance.
  bool blocked_within(const VoxelMap& map, double distance_m) const;

 private:
  Vec3 point_at(double along) const;
  double allowed_speed(const Vec3& drone, double speed_limit, const VoxelMap* map) const;

  FollowConfig config_;
  std::vector<Vec3> path_;
  std::vector<double> marks_;  // distance along the path at each corner
  double total_{0.0};
  double along_{0.0};
  double speed_{0.0};
  Reference reference_{};
};

}  // namespace buzz
