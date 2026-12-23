// The drone's own map: a fixed block of 10 cm voxels around the takeoff point.
// It exists so the drone can avoid obstacles and fly home with no radio link.
#pragma once

#include <array>
#include <cstdint>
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
  std::size_t index(const Cell& c) const {
    return (static_cast<std::size_t>(c.x) * static_cast<std::size_t>(shape_.y) + static_cast<std::size_t>(c.y)) *
               static_cast<std::size_t>(shape_.z) + static_cast<std::size_t>(c.z);
  }
  std::size_t cell_count() const { return evidence_.size(); }
  Cell shape() const { return shape_; }
  double voxel() const { return config_.voxel; }

  bool occupied(const Cell& c) const { return evidence_[index(c)] >= kOccupied; }
  bool known(const Cell& c) const { return evidence_[index(c)] != kUnknown; }
  // True if the drone would touch, or nearly touch, something with its centre here. Outside the map counts as blocked.
  bool blocked(const Cell& c) const { return !inside(c) || hard_[index(c)] > 0; }
  // 0 in the open, up to 1 right next to an obstacle.
  double crowding(const Cell& c) const;
  // True if the drone can fly straight from a to b without coming near anything it has seen.
  bool clear_line(const Vec3& a, const Vec3& b) const;
  // True if something solid lies between two cells. Neither end counts.
  bool solid_between(const Cell& a, const Cell& b) const;

 private:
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
  static constexpr double kSolidShare = 0.15;  // of the rays through a voxel. Dust stays below 0.07

  struct Touch {
    Cell cell;
    std::uint16_t crossed{0};  // rays that came through or ended here
    std::uint16_t hits{0};
    bool seen{false};          // by more than empty rays
  };

  void change(const Cell& c, int delta);
  void mark_near(const Cell& c, int sign);
  template <typename Visit>
  void walk(const Vec3& from, const Vec3& to, Visit visit) const;

  MapConfig config_;
  Cell shape_{};
  Vec3 corner_{};
  std::vector<std::int8_t> evidence_;
  std::vector<std::uint16_t> hard_;  // number of occupied voxels within hard_radius
  std::vector<std::uint16_t> soft_;
  std::vector<Cell> hard_kernel_;
  std::vector<Cell> soft_kernel_;
  std::vector<std::uint32_t> touched_;  // place in touched_list_ plus one, during the current insert
  std::vector<Touch> touched_list_;
  std::uint32_t pictures_{0};
};

}  // namespace buzz
