// Moves a reference point along a path. The autopilot chases that point.
// Speed is limited so the drone can always stop within space it has already seen to be free.
#pragma once

#include <vector>

#include "buzz/voxel_map.hpp"

namespace buzz {

struct FollowConfig {
  double max_speed{1.0};       // m/s, through corners. On a straight way whoever calls says how fast
  double acceleration{0.8};    // m/s^2
  double braking{1.0};         // m/s^2, used to plan stops
  double creep_speed{0.15};    // into space that has not been seen yet
  double narrow_speed{0.3};    // where there is hardly room
  double look_ahead_m{0.8};    // the nose points at the path this far ahead
  double turn_rate{1.2};       // rad/s
  double turn_first_rad{0.6};  // with the nose this far off the drone waits, with less it slows down
  double max_lag_m{0.35};      // wait if the drone falls this far behind the reference
  double lag_speed{0.8};       // m/s. That is enough up to this speed,
  double lag_s{0.7};           // and above it the drone may be so much further behind for each m/s more. It follows 0.5 s late, measured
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
  // end_speed: of the place it leads to, if that moves on. Then the drone does not slow down in front of it.
  void start(std::vector<Vec3> path, double yaw, double end_speed = 0.0);
  // Stay at one point.
  void hold(const Vec3& point, double yaw);
  // Go on from a reference that somebody else has moved so far. A path that starts next begins with its speed.
  void take_over(const Reference& moving);
  // Turn the nose this way while the path goes on, whatever its direction.
  void face(double yaw, double dt);

  // Advance by dt seconds. With a map, obstacles and unseen space ahead slow the reference down. acceleration 0: the usual one.
  Reference update(double dt, const Vec3& drone, double drone_yaw, double speed_limit, const VoxelMap* map, bool turn_to_path = true, double acceleration = 0.0);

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
  double end_speed_{0.0};
  Reference reference_{};
};

}  // namespace buzz
