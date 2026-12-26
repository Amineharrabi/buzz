#include "buzz/vision_gate.hpp"

#include <algorithm>

namespace buzz {
namespace {

// What the flow sensor felt minus what vision saw, level and in the vision frame. Empty without flow.
std::optional<Vec3> flow_minus_vision(const VisionEstimate& from, const VisionEstimate& to, const FlowWitness& flow) {
  const auto felt = flow.moved(from.time_s, to.time_s);
  if (!felt) return std::nullopt;
  const Vec3 gap = rotate(from_yaw(yaw_of(to.pose.attitude)), *felt) - (to.pose.position - from.pose.position);
  return Vec3{gap.x, gap.y, 0.0};
}

}  // namespace

// How far vision and the flow sensor have moved apart since then. 0 if that is too short ago to tell, or without flow.
double VisionGate::gap_since(double from_s, const VisionEstimate& now, const FlowWitness& flow) const {
  const auto then = std::find_if(recent_.begin(), recent_.end(), [&](const VisionEstimate& e) { return e.time_s >= from_s - 0.01; });
  if (then == recent_.end() || now.time_s - then->time_s < 0.6 * kCompareS) return 0.0;
  const auto gap = flow_minus_vision(*then, now, flow);
  return gap ? norm_xy(*gap) : 0.0;
}

// The longer test is only for good vision. While vision is weak, the drone follows the flow sensor anyway.
bool VisionGate::disagrees(const VisionEstimate& estimate, bool good, const FlowWitness& flow) {
  const double now = estimate.time_s;
  recent_.push_back(estimate);
  while (recent_.front().time_s < now - kLongS - 0.01) recent_.pop_front();
  if (!good) good_since_s_ = -1.0;
  else if (good_since_s_ < 0.0) good_since_s_ = now;
  if (norm(estimate.velocity) > kMaxSpeed) return true;
  const double quick = gap_since(now - kCompareS, estimate, flow);
  const double slow = good ? gap_since(std::max(now - kLongS, good_since_s_), estimate, flow) : 0.0;
  gap_m_ = std::max(quick, slow);
  return quick > kMaxDisagreementM || slow > kMaxSlideM;
}

// Before takeoff vision must work on the floor too. After landing it only makes the position wander. The ledge of the dock is 7 cm below the
// drone while it waits above it, and the drone needs its position there more than anywhere else.
bool VisionGate::touched_down(double now_s, const FlowWitness& flow) {
  constexpr double kFlyingM = 0.5, kReadyAgainS = 5.0;
  const double height = flow.height(now_s);
  if (height > kFlyingM) flown_ = true;
  if (docking_ || height <= 0.0 || height > kFloorM) down_since_s_ = -1.0;
  else if (down_since_s_ < 0.0) down_since_s_ = now_s;
  if (down_since_s_ >= 0.0 && now_s - down_since_s_ > kReadyAgainS) flown_ = false;
  return flown_ && down_since_s_ >= 0.0;
}

// Replaces vision's own level movement since the last estimate by what the flow sensor felt. Returns the
// correction to the speed, averaged over a longer time because single flow readings are noisy.
Vec3 VisionGate::lean_on_flow(const VisionEstimate& before, const VisionEstimate& now, const FlowWitness& flow) {
  constexpr double kSpeedS = 0.5;
  const auto step = flow_minus_vision(before, now, flow);
  if (!step) return {};
  shift_ = shift_ + rotate(from_yaw(turn_), *step);
  const VisionEstimate* then = &before;
  for (const VisionEstimate& e : recent_) {
    if (e.time_s < now.time_s - kSpeedS || e.time_s >= then->time_s) continue;
    then = &e;
    break;
  }
  const auto gap = flow_minus_vision(*then, now, flow);
  const double dt = now.time_s - then->time_s;
  return gap && dt > 0.0 ? Vec3{gap->x / dt, gap->y / dt, 0.0} : Vec3{};
}

// Silent cameras are a fault, so that always counts as lost. In the dark the flow sensor sees nothing either.
void VisionGate::update_coasting(double now_s, const FlowWitness& flow) {
  if (!vision_lost()) lost_since_s_ = -1.0;
  else if (lost_since_s_ < 0.0) lost_since_s_ = now_s;
  coasting_ = started_ && vision_lost() && cause() != "silence" && now_s - lost_since_s_ < kCoastS && flow.works(now_s);
}

std::optional<VisionOutput> VisionGate::on_estimate(const VisionEstimate& estimate, const PoseHistory& autopilot, const FlowWitness& flow) {
  // The autopilot may not have used an old picture at all, so it never counts as more than weak.
  const bool old = estimate.age_s > kTooOldS;
  TrackingInput input{estimate.matched_enough && !old, estimate.matched_enough || estimate.barely_matched, 0.0, false, false};
  if (last_) {
    const double dt = estimate.time_s - last_->time_s;
    const Vec3 v = last_->velocity;
    const Vec3 predicted = last_->pose.position + Vec3{v.x * dt, v.y * dt, v.z * dt};
    input.position_jump_m = jump_m_ = norm(estimate.pose.position - predicted);
    // In front of the chest everything there is to track lies on the board, a small part of the picture. The estimator then calls itself lost although
    // it is still right to the centimetre. The markers tell at once if it is not.
    if (guided(estimate.time_s) && feeding_ && jump_m_ < kSmoothM) input.barely_matched = true;
  }
  if (!is_finite(estimate.pose.position) || !is_finite(estimate.velocity)) return std::nullopt;  // silence will be noticed
  const std::optional<VisionEstimate> before = last_;
  last_ = estimate;
  // Over the ledge the flow sensor sees a dock that moves with the operator, and for a moment half of it and half of the floor.
  input.disagrees = disagrees(estimate, input.matched_enough, flow) && !guided(estimate.time_s);
  input.on_floor = touched_down(estimate.time_s, flow);
  const bool trusted = !vision_lost();
  monitor_.on_estimate(estimate.time_s, input);
  if (trusted && vision_lost() && cause() == "disagreement") slid_m_ += gap_m_;
  update_coasting(estimate.time_s, flow);
  if (vision_lost()) {
    feeding_ = false;
    return std::nullopt;
  }
  Vec3 correction{};
  if (feeding_ && before && !estimate.matched_enough) correction = lean_on_flow(*before, estimate, flow);
  if (!feeding_) {
    if (started_) {
      const auto here = autopilot.at(estimate.time_s);
      if (!here) return std::nullopt;
      turn_ = wrap_angle(yaw_of(here->attitude) - yaw_of(estimate.pose.attitude));
      shift_ = here->position - rotate(from_yaw(turn_), estimate.pose.position);
      ++resets_;
    }
    started_ = true;
    feeding_ = true;
  }
  const Quaternion turn = from_yaw(turn_);
  return VisionOutput{estimate.time_s, {shift_ + rotate(turn, estimate.pose.position), multiply(turn, estimate.pose.attitude)},
                      rotate(turn, estimate.velocity + correction), resets_};
}

Trust VisionGate::on_tick(double now_s, const FlowWitness& flow) {
  monitor_.on_tick(now_s);
  update_coasting(now_s, flow);
  if (vision_lost()) feeding_ = false;
  return trust();
}

}  // namespace buzz
