// Where the drone meets the operator: at arm's length in front of the chest, at the height of the dock.
// Remembers what the station last said about them. Pure geometry, everything on the drone's map.
#pragma once

#include <optional>

#include "buzz/docking.hpp"
#include "buzz/voxel_map.hpp"

namespace buzz {

struct MeetingConfig {
  double distance_m{1.2};    // from the dock. Nobody reaches the propellers from there, and it is still within 1.5 m if they walk on
  double nearer_m{0.9};      // in a narrow room
  double nearest_m{0.75};    // and this near only in front of somebody who stands, where the drone is about to come closer anyway
  double above_m{0.05};      // over the dock, and so below the face
  double fresh_s{2.5};       // older news only say where to look for them
  double lead_s{0.6};        // the drone is about so late, so it aims for where they will be
  double lead_behind_s{0.4}; // (assumed) and behind them for a little less, or it would aim for a place they have not left yet
  double sure_m{0.6};        // it only goes looking for the dock if its place is known this well
  int directions{16};
  double body_behind_m{0.24};  // the middle of the body is this far behind the dock, see sim/person/walk.py
  double body_radius_m{0.5};   // the drone's centre never goes nearer to it than this: 0.23 m of shoulder, 0.07 of drone, and some room (assumed)
  double clear_of_body_m{0.7}; // (assumed) and where there is a choice, not nearer than this
  // Past somebody who walks. The drone foresees how near it will come to them on every way it could take.
  double shyness{10.0};        // (assumed) a metre less than clear_of_body_m counts as so many metres of detour
  double fear{30.0};           // (assumed) and a metre less than body_radius_m as so many more
  double fastest_m_s{1.3};     // follow_speed and give_way_acceleration of the navigator, and narrow_speed of the path follower
  double narrow_m_s{0.3};
  double gets_going_m_s2{2.0};
  double starts_late_s{0.3};   // (assumed) news from the station, and tilting
  double stays_m{3.0};         // (assumed) turning round on such a way counts as so many metres
  double lets_pass_m{2.0};     // somebody as near as that who comes straight at the drone may also be let past
  double in_way_m{3.0};        // a place in the way of somebody who walks counts as so much further: where there is room the drone steps aside, and lets them pass
  double in_way_cos{0.6};      // that is, less than 53 degrees off the way they walk
  double walks_m_s{0.2};       // slower than this is swaying
  double unseen_m{1.0};        // (assumed) and so does one behind space it has not seen, where it can only creep
  double worth_going_m{0.05};  // a place in front of somebody who stands has to be better than where the drone is by this much
};

class Meeting {
 public:
  explicit Meeting(MeetingConfig config = {}) : config_(config) {}

  void see(const DockPlace& place) { place_ = place; }
  bool known() const { return place_.has_value(); }
  bool fresh(double now_s) const { return place_ && now_s - place_->time_s < config_.fresh_s; }
  const DockPlace& place() const { return *place_; }
  // Good enough to go for the dock now.
  bool ready(double now_s) const { return fresh(now_s) && place_->standing && place_->sigma_m < config_.sure_m; }
  double reach_m() const { return config_.distance_m; }
  // The middle of their body, now. And how near the drone may come to it.
  Vec3 body(double now_s) const;
  double body_radius_m() const { return config_.body_radius_m; }
  // Where the line from a place further away to one nearer than reach_m() gets that near.
  Vec3 edge(const Vec3& outside, const Vec3& inside) const;

  // The best free place around the operator for a drone that comes from there: in front of them if they stand, else on the nearest side.
  // Nothing if there is no room on any side, or nobody knows where they are. The way there may lead around corners, and around them.
  std::optional<Vec3> point(const VoxelMap& map, const Vec3& drone, double now_s) const;
  // The best one the drone can fly to in a straight line that keeps clear of their body. From behind somebody who stands that is one further round
  // to their front. Nothing if none is better than where the drone is, although a better one exists: then the way has to be planned.
  // In front of somebody who walks it leads out of their way. bound_for: where the drone is going already, or where it is.
  std::optional<Vec3> straight_to(const VoxelMap& map, const VehicleState& drone, const Vec3& bound_for, double now_s) const;
  // How far in front of the dock the drone can wait and look for the markers, at most this far. Nothing if the drone is not in front of the
  // chest, or something is in the way from there or from the waiting point to the dock.
  std::optional<double> room_in_front(const VoxelMap& map, const Vec3& drone, double most_m, double nearer_m) const;

 private:
  double age_s(double now_s) const;
  Vec3 centre(const Vec3& out, double now_s) const;
  // Of a place in this direction, seen from the dock, and this far from the drone. The least is best.
  double cost_of(const Vec3& out, double far_m) const;
  bool clear_of_body(const Vec3& from, const Vec3& to, double now_s) const;
  // How near the drone comes to the middle of the body of somebody who walks, on the way to a place that goes along with them or stays where it is.
  double passes_at(const VehicleState& drone, const Vec3& to, bool goes_along, double fastest_m_s, double now_s) const;
  std::optional<Vec3> further_round(const VoxelMap& map, const VehicleState& drone, double now_s) const;
  std::optional<Vec3> out_of_their_way(const VoxelMap& map, const VehicleState& drone, const Vec3& bound_for, double now_s) const;
  std::optional<Vec3> free_place(const VoxelMap& map, const Vec3& out, double distance_m, double now_s) const;

  MeetingConfig config_;
  std::optional<DockPlace> place_{};
};

}  // namespace buzz
