#include "buzz/hover_mission.hpp"

#include <algorithm>
#include <stdexcept>

namespace buzz {

std::string_view to_string(HoverPhase phase) {
  switch (phase) {
    case HoverPhase::kWaitEstimate: return "wait_estimate";
    case HoverPhase::kArming: return "arming";
    case HoverPhase::kClimbing: return "climbing";
    case HoverPhase::kHolding: return "holding";
    case HoverPhase::kLanding: return "landing";
    case HoverPhase::kDone: return "done";
    case HoverPhase::kAborted: return "aborted";
  }
  return "unknown";
}

HoverMission::HoverMission(HoverConfig config) : config_(config) {
  if (config_.height_m <= 0.0 || config_.hold_s < 0.0 || config_.climb_speed_m_s <= 0.0) {
    throw std::invalid_argument("hover height and climb speed must be positive");
  }
}

Vec3 HoverMission::hold_point() const { return home_ + Vec3{0.0, 0.0, config_.height_m}; }

void HoverMission::enter(HoverPhase phase, double now) {
  phase_ = phase;
  phase_start_s_ = now;
}

void HoverMission::abort(std::string_view reason, double now) {
  aborted_ = true;
  reason_ = reason;
  enter(HoverPhase::kLanding, now);
}

HoverCommand HoverMission::update(const VehicleState& state) {
  const double now = state.time_s;
  const double dt = std::clamp(now - last_time_s_, 0.0, 0.1);
  last_time_s_ = now;
  const bool usable = state.estimate_valid && is_finite(state.position);

  switch (phase_) {
    case HoverPhase::kWaitEstimate:
      if (!usable) {
        valid_since_s_ = -1.0;
      } else if (valid_since_s_ < 0.0) {
        valid_since_s_ = now;
      } else if (now - valid_since_s_ >= config_.estimate_settle_s) {
        home_ = state.position;
        home_yaw_ = state.yaw;
        enter(HoverPhase::kArming, now);
      }
      break;

    case HoverPhase::kArming:
      if (!usable) {
        // Still on the ground: going back to waiting is safe.
        valid_since_s_ = -1.0;
        enter(HoverPhase::kWaitEstimate, now);
      } else if (state.armed && state.offboard) {
        enter(HoverPhase::kClimbing, now);
      } else if (in_phase_s(now) > config_.arming_timeout_s) {
        aborted_ = true;
        reason_ = "arming refused";
        enter(HoverPhase::kAborted, now);
      }
      break;

    case HoverPhase::kClimbing:
      target_height_m_ = std::min(config_.height_m, target_height_m_ + config_.climb_speed_m_s * dt);
      if (!usable) {
        abort("position estimate lost", now);
      } else if (!state.armed) {
        abort("disarmed in flight", now);
      } else if (norm(state.position - hold_point()) < config_.arrive_tolerance_m) {
        enter(HoverPhase::kHolding, now);
      } else if (in_phase_s(now) > config_.climb_timeout_s) {
        abort("climb timed out", now);
      }
      break;

    case HoverPhase::kHolding:
      if (!usable) {
        abort("position estimate lost", now);
      } else if (!state.armed) {
        abort("disarmed in flight", now);
      } else if (norm(state.position - hold_point()) > config_.max_drift_m) {
        abort("drifted too far from the hold point", now);
      } else if (in_phase_s(now) >= config_.hold_s) {
        enter(HoverPhase::kLanding, now);
      }
      break;

    case HoverPhase::kLanding:
      if (state.landed && !state.armed) {
        enter(aborted_ ? HoverPhase::kAborted : HoverPhase::kDone, now);
      } else if (in_phase_s(now) > config_.landing_timeout_s) {
        aborted_ = true;
        if (reason_.empty()) reason_ = "landing timed out";
        enter(HoverPhase::kAborted, now);
      }
      break;

    case HoverPhase::kDone:
    case HoverPhase::kAborted:
      break;
  }

  HoverCommand command;
  command.phase = phase_;
  command.reason = reason_;
  command.target = home_ + Vec3{0.0, 0.0, target_height_m_};
  command.yaw = home_yaw_;
  const bool flying = phase_ == HoverPhase::kClimbing || phase_ == HoverPhase::kHolding;
  command.stream_setpoint = flying || phase_ == HoverPhase::kArming;
  // PX4 needs a steady setpoint stream before it accepts offboard mode.
  const bool stream_warm = phase_ == HoverPhase::kArming && in_phase_s(now) > 1.0;
  command.request_offboard = stream_warm && !state.offboard;
  command.request_arm = stream_warm && state.offboard && !state.armed;
  command.request_land = phase_ == HoverPhase::kLanding;
  return command;
}

}  // namespace buzz
