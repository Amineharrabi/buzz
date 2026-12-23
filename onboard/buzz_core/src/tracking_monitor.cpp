#include "buzz/tracking_monitor.hpp"

namespace buzz {

std::string_view to_string(Trust trust) {
  switch (trust) {
    case Trust::kGood: return "good";
    case Trust::kShaky: return "shaky";
    case Trust::kLost: return "lost";
  }
  return "unknown";
}

void TrackingMonitor::settle(double now_s, Trust seen) {
  if (seen == Trust::kLost) usable_since_s_ = -1.0;
  else if (usable_since_s_ < 0.0) usable_since_s_ = now_s;
  if (seen != Trust::kGood) good_since_s_ = -1.0;
  else if (good_since_s_ < 0.0) good_since_s_ = now_s;

  if (seen == Trust::kGood && now_s - good_since_s_ >= config_.recover_s) {
    trust_ = Trust::kGood;
  } else if (seen == Trust::kLost || (seen == Trust::kShaky && trust_ == Trust::kGood)) {
    trust_ = seen;  // getting worse takes effect at once
  } else if (trust_ == Trust::kLost && now_s - usable_since_s_ >= config_.recover_weak_s) {
    trust_ = Trust::kShaky;
  }
}

Trust TrackingMonitor::on_estimate(double now_s, const TrackingInput& input) {
  last_estimate_s_ = now_s;
  const bool none = !input.matched_enough && !input.barely_matched;
  if (input.matched_enough) weak_since_s_ = -1.0;
  else if (weak_since_s_ < 0.0) weak_since_s_ = now_s;
  if (!none) lost_since_s_ = -1.0;
  else if (lost_since_s_ < 0.0) lost_since_s_ = now_s;

  if (input.on_floor || input.disagrees || input.position_jump_m > config_.max_jump_m || (none && now_s - lost_since_s_ >= config_.lost_s)) {
    if (trust_ != Trust::kLost) cause_ = input.on_floor ? "touchdown" : input.disagrees ? "disagreement" : none ? "no matches" : "a jump";
    settle(now_s, Trust::kLost);
  } else if (weak_since_s_ >= 0.0) {
    // A short weak spell neither lowers trust nor counts as good.
    if (now_s - weak_since_s_ >= config_.weak_s) settle(now_s, Trust::kShaky);
    else good_since_s_ = -1.0;
    if (none) usable_since_s_ = -1.0;
  } else {
    settle(now_s, Trust::kGood);
  }
  return trust_;
}

Trust TrackingMonitor::on_tick(double now_s) {
  if (last_estimate_s_ < 0.0 || now_s - last_estimate_s_ > config_.silent_s) {
    if (trust_ != Trust::kLost) cause_ = "silence";
    settle(now_s, Trust::kLost);
  }
  return trust_;
}

}  // namespace buzz
