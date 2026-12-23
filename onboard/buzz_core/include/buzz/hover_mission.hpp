// Take off, hold a point, land. The first onboard behaviour, and the M0 acceptance test.
// Pure logic: time and vehicle state go in, commands come out. No ROS, no clock, no I/O.
#pragma once

#include <string_view>

#include "buzz/frames.hpp"

namespace buzz {

struct VehicleState {
  double time_s{0.0};  // simulation or vehicle time, never wall-clock
  Vec3 position{};     // ENU, metres
  Vec3 velocity{};     // ENU, m/s
  double yaw{0.0};     // ENU, radians
  bool estimate_valid{false};
  bool armed{false};
  bool offboard{false};
  bool landed{true};
};

enum class HoverPhase { kWaitEstimate, kArming, kClimbing, kHolding, kLanding, kDone, kAborted };

std::string_view to_string(HoverPhase phase);

struct HoverConfig {
  double height_m{1.0};
  double hold_s{30.0};
  double climb_speed_m_s{0.4};
  double arrive_tolerance_m{0.05};
  double estimate_settle_s{2.0};   // the estimate must stay valid this long before arming
  double arming_timeout_s{20.0};
  double climb_timeout_s{15.0};
  double landing_timeout_s{15.0};
  double max_drift_m{1.0};         // further than this from the hold point means abort and land
};

struct HoverCommand {
  HoverPhase phase{HoverPhase::kWaitEstimate};
  bool stream_setpoint{false};  // PX4 leaves offboard mode if this stream stops
  Vec3 target{};                // ENU
  double yaw{0.0};              // ENU
  bool request_offboard{false};
  bool request_arm{false};
  bool request_land{false};
  std::string_view reason{};    // why the mission aborted, if it did
};

class HoverMission {
 public:
  explicit HoverMission(HoverConfig config);

  // Advance the mission. Call once per state estimate.
  HoverCommand update(const VehicleState& state);

  HoverPhase phase() const { return phase_; }
  Vec3 hold_point() const;

 private:
  void enter(HoverPhase phase, double now);
  void abort(std::string_view reason, double now);
  double in_phase_s(double now) const { return now - phase_start_s_; }

  HoverConfig config_;
  HoverPhase phase_{HoverPhase::kWaitEstimate};
  double phase_start_s_{0.0};
  double last_time_s_{0.0};
  double valid_since_s_{-1.0};
  double target_height_m_{0.0};  // height above the takeoff point
  Vec3 home_{};
  double home_yaw_{0.0};
  bool aborted_{false};
  std::string_view reason_{};
};

}  // namespace buzz
