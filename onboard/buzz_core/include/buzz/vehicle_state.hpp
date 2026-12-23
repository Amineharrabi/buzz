// What the autopilot reports about the drone.
#pragma once

#include "buzz/frames.hpp"

namespace buzz {

struct VehicleState {
  double time_s{0.0};  // simulation or vehicle time, never wall-clock
  Vec3 position{};     // ENU, metres
  Vec3 velocity{};     // ENU, m/s
  double yaw{0.0};     // ENU, radians
  bool estimate_valid{false};  // the autopilot can hold position, by vision or by its flow and range sensors
  bool flow_works{true};       // the flow sensor measures movement right now
  bool armed{false};
  bool offboard{false};
  bool landed{true};
};

}  // namespace buzz
