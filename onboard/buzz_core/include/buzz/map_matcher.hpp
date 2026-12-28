// Finds out how far the position has drifted, by comparing what the depth camera sees with the drone's own map.
// Without vision only the flow sensor is left, and it is off by metres after a trip through a building. The walls are not.
#pragma once

#include <array>
#include <cmath>
#include <optional>
#include <vector>

#include "buzz/drift.hpp"
#include "buzz/frames.hpp"
#include "buzz/voxel_map.hpp"

namespace buzz {

// From the frame of the position estimate, which drifts, to the map: turn around the z axis, then shift.
struct FrameFix {
  double yaw{0.0};
  Vec3 shift{};
  Vec3 turned(const Vec3& v) const;
  Vec3 to_map(const Vec3& p) const { return turned(p) + shift; }
  Vec3 from_map(const Vec3& p) const;
  Vec3 turned_back(const Vec3& v) const;
};

struct MatcherConfig {
  int points{250};               // of a picture that are compared
  double nearest_m{0.4};         // closer points are often dust, or the drone's own guards
  double furthest_m{4.5};
  double reach_m{0.3};           // a point belongs to a surface this close to it
  double reach_end_m{0.15};      // and in the last rounds this close
  int rounds{5};
  double point_sigma_m{0.05};
  double points_per_fact{20.0};  // neighbouring points err together, so this many count as one
  int least_matches{60};
  // While vision works, only this share of its usual drift is allowed for. With all of it, the map pulled the drone away from a position that was
  // right (docs/decisions.md D82).
  double vision_drift{0.5};
  // When vision comes back after it was lost, the position can jump within a second. If so few of the points that should
  // lie on a known wall do so, the drone looks for itself this far around, and believes it if so many more fit.
  // Floors and ceilings do not count: they always fit after a jump sideways. It only looks within the first metres after
  // vision has come back. At any other time there is no jump to find, only a wrong place that happens to fit better.
  double lost_below{0.6};
  double jump_m{0.3};
  double jump_better{0.2};
  double jump_within_m{3.0};
  // After it moved blindly it can be further away than that. Then it first compares places on a grid this far around.
  double search_m{1.0};
  double search_least{0.5};      // and only believes a place where at least this share of all points lies on something known
  double search_better{0.1};     // than where it believes it is: so much larger a share fits
  double search_within_m{10.0};  // flown since vision came back. It may take a while to reach a place that it knew before
};

class MapMatcher {
 public:
  explicit MapMatcher(MatcherConfig config = {});

  // Forget the drift so far: from now on both frames are the same.
  void restart();

  // For this long nothing measured how the drone moved, so the position may be off by much more than the way flown tells.
  void moved_blindly(double seconds);
  // Vision was cut off because the position had slid away by about this much.
  void slid(double metres);

  // Rays in the frame of the position estimate. Only what is on the map already helps, so call this before adding them to it.
  void match(const VoxelMap& map, const Vec3& origin, const std::vector<VoxelMap::Ray>& rays, Trust trust);
  // A picture was taken from here that must not change the fix. The drone has drifted all the same, and the next match has to know how far.
  void skip(const Vec3& origin, Trust trust);

  const FrameFix& fix() const { return fix_; }
  bool matched() const { return matched_; }  // whether the last picture fitted the map
  // It moved blindly for a while and vision is not back. Even if what it sees fits the map, it may have slid along a wall.
  bool astray() const { return blind_s_ > 0.5; }

 private:
  struct Plane {
    Vec3 middle{}, normal{};
    double thickness{0.0};
    bool valid{false};
  };
  using Four = std::array<double, 4>;         // shift x, y, z and heading
  using Square = std::array<std::array<double, 4>, 4>;

  // The flat piece of the map around a cell, if there is one.
  Plane plane_at(const VoxelMap& map, const Cell& middle) const;
  struct Match {
    Four change{};       // of the fix, seen from the drone
    Square spread{};
    int matches{0};
    int against{0};      // points in the middle of known free space
    double share{1.0};   // of the points that should lie on a known wall. 1 if there are hardly any
  };
  std::optional<Match> align(const VoxelMap& map, const Vec3& at, const std::vector<Vec3>& points, const Square& spread) const;
  std::optional<Match> search_around(const VoxelMap& map, const Vec3& at, const std::vector<Vec3>& points, const std::optional<Match>& here);
  std::optional<Match> align_after_a_jump(const VoxelMap& map, const Vec3& at, const std::vector<Vec3>& points, const Vec3& offset) const;
  Vec3 likeliest_offset(const VoxelMap& map, const Vec3& at, const std::vector<Vec3>& points) const;
  static Plane fit(const std::vector<Vec3>& spots, double voxel);
  void drift_since(const Vec3& origin, Trust trust);

  MatcherConfig config_;
  std::vector<Cell> kernel_;
  FrameFix fix_{};
  Square spread_{};  // covariance of the fix at the drone
  std::optional<Vec3> last_;
  double blind_s_{0.0};              // without a break, or since vision was good
  bool strayed_{false};              // moved blindly, and has not found its place on the map since
  double since_lost_m_{INFINITY};  // flown since vision came back
  bool matched_{false};
};

}  // namespace buzz
