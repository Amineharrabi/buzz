// The drone's own map: a fixed block of 10 cm voxels around the takeoff point.
// It exists so the drone can avoid obstacles and fly home with no radio link.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include "buzz/frames.hpp"

namespace buzz {

struct Cell {
  int x{0};
  int y{0};
  int z{0};
  bool operator==(const Cell&) const = default;
};

struct MapConfig {
  Vec3 size{28.0, 28.0, 11.0};  // metres
  double below_start{1.0};      // how much of the height lies below the takeoff point
  double voxel{0.1};
  double hard_radius{0.20};     // the drone's centre never goes closer than this to an occupied voxel's centre
  double soft_radius{0.40};     // closer than this is allowed, but costs extra
};

class VoxelMap {
 public:
  explicit VoxelMap(MapConfig config = {});

  // Forget everything and put this point in the middle.
  void restart_at(const Vec3& centre);

  // Add one depth picture as end points in map coordinates. A point with hit=false only clears the way to it.
  // An empty ray got no answer at all: that removes old obstacles on its way, but does not prove the way is free.
  struct Ray {
    Vec3 end{};
    bool hit{true};
    bool empty{false};
  };
  // In dusty air, close echoes only count where a fair share of the rays through a voxel ends in it. Thin wires
  // get lost that way, but without it the drone sees a wall of dust right in front of its nose.
  void insert(const Vec3& origin, const std::vector<Ray>& rays, bool dusty = false);

  // Glass: solid for good, although the camera sees through it. It fills the plane around the point up to the
  // first solid edge or the radius, except where the drone has already flown.
  void add_glass(const Vec3& point, const Vec3& normal, double radius, const std::vector<Vec3>& flown);

  bool inside(const Cell& c) const;
  Cell cell(const Vec3& p) const;
  Vec3 centre(const Cell& c) const;
  // Where inside its voxel a surface was seen, on average of the first sightings. Before drift could blur it.
  Vec3 surface(const Cell& c) const;
  std::size_t index(const Cell& c) const {
    return (static_cast<std::size_t>(c.x) * static_cast<std::size_t>(shape_.y) + static_cast<std::size_t>(c.y)) *
               static_cast<std::size_t>(shape_.z) + static_cast<std::size_t>(c.z);
  }
  std::size_t cell_count() const { return evidence_.size(); }
  Cell shape() const { return shape_; }
  double voxel() const { return config_.voxel; }

  // Nothing is known about places outside the map.
  bool occupied(const Cell& c) const { return inside(c) && evidence_[index(c)] >= kOccupied; }
  bool known(const Cell& c) const { return inside(c) && evidence_[index(c)] != kUnknown; }
  // True if the drone would touch, or nearly touch, something with its centre here. Outside the map counts as blocked.
  bool blocked(const Cell& c) const {
    return !inside(c) || underground(c) || (somebody_ && near_somebody(c)) || (hard_[index(c)] > 0 && (!squeezing_ || !known(c) || touching(c)));
  }
  // Somebody is here, and the drone keeps this far away from them at any height. They are no part of the map: a person on it stays there for
  // seconds after they have walked on. Nothing: nobody is, or it does not matter now.
  void somebody_at(const std::optional<Vec3>& place, double radius_m = 0.0) {
    somebody_ = place;
    somebody_radius_m_ = radius_m;
  }
  // The drone started on the ground, so unseen space that low is taken for ground. Without this it plans tunnels below
  // walls when it looks for another way home. Stairs down into a cellar are fine as soon as it has seen them.
  bool underground(const Cell& c) const { return c.z < above_ground_ && !known(c); }
  // On the way home the drone may go through gaps that are a little too narrow for comfort: it came in through one,
  // and since then its position has drifted a few centimetres. Such places cost a lot, so any wider way wins.
  // Only through what it has seen to be free: next to every wall there are unseen cracks that lead nowhere.
  void allow_squeezing(bool allowed) { squeezing_ = allowed; }
  bool narrow(const Cell& c) const { return inside(c) && hard_[index(c)] > 0; }
  // 0 in the open, up to 1 right next to an obstacle, more where the drone has to squeeze through.
  double crowding(const Cell& c) const;
  // True if the drone can fly straight from a to b without coming near anything it has seen.
  bool clear_line(const Vec3& a, const Vec3& b) const;
  // The same, and all of it was seen to be free.
  bool seen_line(const Vec3& a, const Vec3& b) const;
  // True if something solid lies between two cells. Neither end counts.
  bool solid_between(const Cell& a, const Cell& b) const;

 private:
  bool near_somebody(const Cell& c) const { return norm_xy(centre(c) - *somebody_) < somebody_radius_m_; }

  static constexpr std::int8_t kUnknown = -128;
  static constexpr std::int8_t kFreest = -4;
  static constexpr std::int8_t kOccupied = 5;
  static constexpr std::int8_t kMost = 30;
  static constexpr std::int8_t kGlass = 127;
  // Seen this clearly, an obstacle fades four times more slowly. Glass is visible from straight ahead only,
  // and every glance through it from the side would otherwise wipe it out.
  static constexpr std::int8_t kFirm = 14;
  static constexpr std::int8_t kHit = 3;  // two sightings make an obstacle, so one false echo does not

  static constexpr double kDustReachM = 1.7;    // further away dust echoes are too weak to be seen
  static constexpr double kSqueeze = 4.0;       // crowding in a narrow place
  static constexpr double kSolidShare = 0.15;  // of the rays through a voxel. Dust stays below 0.07

  struct Spot {  // place inside a voxel, in 1/254 of its size from the centre
    std::array<std::int8_t, 3> off{};
    std::uint8_t sightings{0};
  };
  static constexpr int kSightings = 40;
  static constexpr double kOverGroundM = 0.2;

  struct Touch {
    Cell cell;
    std::uint16_t crossed{0};  // rays that came through or ended here
    std::uint16_t hits{0};
    bool seen{false};          // by more than empty rays
  };

  // Something solid is in this cell or the next.
  bool touching(const Cell& c) const;
  void change(const Cell& c, int delta);
  void remember_surface(const Cell& c, const Vec3& p);
  void mark_near(const Cell& c, int sign);
  template <typename Visit>
  void walk(const Vec3& from, const Vec3& to, Visit visit) const;

  MapConfig config_;
  Cell shape_{};
  Vec3 corner_{};
  int above_ground_{0};  // the lowest layer of cells that is not taken for ground
  std::vector<std::int8_t> evidence_;
  std::vector<Spot> spots_;
  std::vector<std::uint16_t> hard_;  // number of occupied voxels within hard_radius
  std::vector<std::uint16_t> soft_;
  std::vector<Cell> hard_kernel_;
  std::vector<Cell> soft_kernel_;
  std::vector<std::uint32_t> touched_;  // place in touched_list_ plus one, during the current insert
  std::vector<Touch> touched_list_;
  std::uint32_t pictures_{0};
  bool squeezing_{false};
  std::optional<Vec3> somebody_{};
  double somebody_radius_m_{0.0};
};

}  // namespace buzz
