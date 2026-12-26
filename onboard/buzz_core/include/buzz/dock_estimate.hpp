// Where the dock on the operator's chest is, worked out from pictures of its markers.
// The pictures come late, are noisy and sometimes wrong. The dock sways with the operator, and the drone's own position drifts.
// Both look the same from here and are followed together, so everything is in the frame of the drone's position estimate.
#pragma once

#include <array>
#include <vector>

#include "buzz/frames.hpp"
#include "buzz/pose.hpp"

namespace buzz {

// One marker of the board as a picture shows it, in the drone's frame when that picture was taken: x along the nose, y left, z up.
// The tilt has to be taken out first, because VehicleState does not carry it. One degree of tilt is 2 cm of height at 1.1 m.
struct MarkerSeen {
  double time_s{0.0};     // when the picture was taken, not when it arrived
  int id{0};
  Vec3 position{};        // of the middle of the marker
  Quaternion attitude{};  // not used: seen from the front it is mostly noise, and it can flip
};

// A marker on the board, in the dock's frame: x the way the chest faces, y to the operator's left, z up, origin at the centre
// of a docked drone.
struct DockMarker {
  int id{0};
  double side_m{0.0};  // outer edge of the black square
  Vec3 place{};        // of its middle
};

struct DockEstimateConfig {
  // tag36h11. The board stands 1 cm in front of the chest. The large marker shows the way until 0.2 m in front of the cameras. The small
  // ones, five in a row, take over from 0.27 m on. Above the ledge the cameras are 6 cm in front of them and see them from 2.2 to 6.8 cm over the dock,
  // each the one on its own side. The distance between them gives the heading.
  std::vector<DockMarker> markers{{0, 0.09, {-0.11, 0.0, 0.115}},    {1, 0.02, {-0.11, 0.052, 0.045}},  {2, 0.02, {-0.11, 0.026, 0.045}},
                                  {3, 0.02, {-0.11, 0.0, 0.045}},    {4, 0.02, {-0.11, -0.026, 0.045}}, {5, 0.02, {-0.11, -0.052, 0.045}}};
  double camera_ahead_m{0.05};   // the cameras sit this far in front of the drone's centre, see config/airframes. That one is 2.5 cm further
                                 // left and one further right hardly changes the errors below, so it is left out
  double focal_px{343.0};        // 640 pixels across 86 degrees
  double corner_px{0.3};         // (assumed) typical error of a marker's corner. Published errors are smaller, with sharper cameras
  double size_error{0.01};       // (assumed) share by which a marker looks too large or too small, from print and blur. Its distance is off by as much
  double aim_rad{0.005};         // (assumed) typical error of the direction, from the tilt and heading at the time of the picture
  double least_error_m{0.001};   // (assumed) no marker is placed better than this, however near. Published: 0.4 mm within 0.5 m
  double place_yaw_error{0.15};  // (assumed) typical error of the heading the station gives
  Vec3 sway_m{0.0105, 0.006, 0.002};  // a standing person sways by 10 mm forwards and 6 mm sideways (RMS) and breathes 3 mm (published
                                      // estimates). Up and down is a guess
  double sway_hz{0.5};           // half of it below 0.33 Hz, the rest up to 1 Hz. This and the damping fit that best, 0.35 s ahead
  double sway_damping{0.5};
  double wander{0.012};          // measured in the full simulator, 0.004 on paper: of the place the operator sways around, as the drone sees it: mostly its own drift. Metres per
                                 // square root of a second
  double sway_turn{0.02};        // (assumed) of the operator, radians per square root of a second
  double gate{4.0};              // a marker this many standard deviations off is not believed
  double least_gate_m{0.04};     // but one this close always is: with weak vision the drone's own position slides by 1 to 2 cm within half a second
  int confirm{4};                // so many moments have to agree before the dock counts as found. Two cameras at one moment count once
  int max_refused{3};            // after so many moments in a row at which nothing fits, it must be the dock that has moved
  double agree_m{0.1};           // but only if those markers agree this well about where it is now. Wrong ones do not, and an operator who walks
                                 // gets this far between two pictures
};

// The dock at one moment, in the frame of the drone's position estimate.
struct DockFix {
  Vec3 position{};
  double yaw{0.0};
  Vec3 velocity{};
  Vec3 middle{};            // the place it swings around
  double sigma_m{0.0};      // typical level error, with the sway since the last picture
};

// A Kalman filter. The dock swings around a place that wanders slowly, because somebody who stands always sways back. That foresees
// the sway about a third better than going on at the last speed.
class DockEstimate {
 public:
  explicit DockEstimate(DockEstimateConfig config = {}) : config_(std::move(config)) {}

  // Forget all pictures. The heading is all that is needed from the station.
  void restart(double yaw);
  // eye: where the drone was when the picture was taken. Returns false if the marker is unknown, too old or not believed.
  bool see(const MarkerSeen& marker, const Pose& eye);
  // The drone's position estimate has jumped from one pose to another. The dock stays where it is, seen from the drone.
  void carry(const Pose& from, const Pose& to);

  bool found() const { return agreed_ >= config_.confirm; }
  double last_seen_s() const { return belief_.time_s; }  // when the last believed picture was taken
  double sigma_m() const { return level_error(belief_); }  // typical level error at that moment. Later ones also contain sway nobody can foresee
  int breaks() const { return breaks_; }                 // times the dock was suddenly somewhere else
  DockFix at(double time_s) const;                       // also a little ahead

 private:
  // The place it swings around, its heading, and in the dock's own axes how far it is from that place and how fast it swings.
  static constexpr std::size_t kSize = 10;
  using Row = std::array<double, kSize>;
  struct Belief {
    double time_s{-1e9};
    Row mean{};
    std::array<Row, kSize> spread{};
  };
  static Vec3 position(const Row& mean);
  struct Sight;  // one marker, with its errors along and across the line of sight

  static double level_error(const Belief& belief);
  Row stir() const;  // typical size of the swing, squared, and of its speed
  Belief ahead(const Belief& from, double dt) const;
  void begin(const Sight& sight, double time_s);

  DockEstimateConfig config_;
  Belief belief_{};
  int agreed_{0};           // moments since it began
  int refused_{0};          // in a row
  double refused_s_{-1e9};  // the last of them
  Vec3 refused_at_{};       // and where it had the dock
  int breaks_{0};
};

// From a place in the dock's frame to the frame of the drone's position estimate, and back.
Vec3 from_dock(const DockFix& dock, const Vec3& place);
Vec3 to_dock(const DockFix& dock, const Vec3& place);

}  // namespace buzz
