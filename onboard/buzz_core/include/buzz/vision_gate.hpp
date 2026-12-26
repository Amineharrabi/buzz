// Decides whether vision may steer the autopilot. Unreliable vision is cut off, and the autopilot then holds
// on its flow and range sensors. When vision is good again, it is lined up with where the autopilot thinks
// it is, so the position never jumps. Weak vision only gives height and attitude: well matched it is at most
// 0.05 m/s wrong, but weak up to 0.18 m/s, so the flow sensor says how far the drone moved over the floor.
#pragma once

#include <deque>
#include <optional>

#include "buzz/flow_witness.hpp"
#include "buzz/pose.hpp"
#include "buzz/tracking_monitor.hpp"

namespace buzz {

struct VisionEstimate {
  double time_s{0.0};
  Pose pose{};
  Vec3 velocity{};
  bool matched_enough{false};
  bool barely_matched{false};
  double age_s{0.0};  // since the picture was taken
};

struct VisionOutput {
  double time_s{0.0};
  Pose pose{};
  Vec3 velocity{};
  int resets{0};  // goes up by one each time vision was lined up again
};

class VisionGate {
 public:
  static constexpr double kCompareS = 1.0;         // movement over this time is compared with the flow sensor
  static constexpr double kMaxDisagreementM = 0.2;  // in that time. Weak vision is usually off by 0.01, at worst 0.06
  static constexpr double kLongS = 3.0;             // vision can call itself good and still slide away slowly,
  static constexpr double kMaxSlideM = 0.35;        // so this is the limit over a longer time of good vision
  static constexpr double kFloorM = 0.10;           // the drone never flies this low, except to land
  static constexpr double kCoastS = 5.0;            // so long the flow sensor alone is good enough to carry on slowly
  static constexpr double kMaxSpeed = 3.0;          // m/s. The drone cannot fly this fast
  static constexpr double kGuidedS = 0.6;           // since the last marker. They come ten times a second
  static constexpr double kSmoothM = 0.03;          // from one estimate to the next, off from where its speed would have taken it
  static constexpr double kTooOldS = 0.35;          // the autopilot throws away what is older than 0.4 s (EKF2_DELAY_MAX)

  explicit VisionGate(MonitorConfig config = {}) : monitor_(config) {}

  // Returns what to send to the autopilot, or nothing while vision is not to be trusted.
  // autopilot holds the autopilot's own recent positions, flow what the flow sensor says about recent movement.
  std::optional<VisionOutput> on_estimate(const VisionEstimate& estimate, const PoseHistory& autopilot, const FlowWitness& flow);

  // Call regularly, so that silence is noticed too.
  Trust on_tick(double now_s, const FlowWitness& flow);

  // The drone is on its way onto the ledge on the operator's chest, and what the range sensor sees there is not the floor.
  void set_docking(bool docking) { docking_ = docking; }
  // A marker on the operator's chest was in sight. Only as long as they are, something else watches over the position, and weaker vision will do.
  void see_marker(double now_s) { marker_s_ = now_s; }

  // The estimator was restarted, so its next output has nothing to do with its last one.
  void forget() {
    last_.reset();
    recent_.clear();
  }

  // How far the position can be believed. A short loss of vision only makes it shaky, if the flow sensor works.
  Trust trust() const { return coasting_ ? Trust::kShaky : monitor_.trust(); }
  bool vision_lost() const { return monitor_.trust() == Trust::kLost; }
  std::string_view cause() const { return monitor_.cause(); }
  double jump_m() const { return jump_m_; }  // how far the last estimate was from the expected position
  bool feeding() const { return feeding_; }
  int resets() const { return resets_; }
  // How far the position has slid away in all, before vision was cut off for that.
  double slid_m() const { return slid_m_; }

 private:
  bool disagrees(const VisionEstimate& estimate, bool good, const FlowWitness& flow);
  double gap_since(double from_s, const VisionEstimate& now, const FlowWitness& flow) const;
  bool touched_down(double now_s, const FlowWitness& flow);
  Vec3 lean_on_flow(const VisionEstimate& before, const VisionEstimate& now, const FlowWitness& flow);
  void update_coasting(double now_s, const FlowWitness& flow);

  TrackingMonitor monitor_;
  bool feeding_{false};
  double jump_m_{0.0};
  double gap_m_{0.0};         // between vision and the flow sensor at the moment
  double slid_m_{0.0};
  double good_since_s_{-1.0};
  bool started_{false};
  bool flown_{false};
  double down_since_s_{-1.0};
  bool docking_{false};
  double marker_s_{-1e9};
  bool guided(double now_s) const { return docking_ && now_s - marker_s_ < kGuidedS; }
  bool coasting_{false};
  double lost_since_s_{-1.0};
  int resets_{0};
  double turn_{0.0};   // yaw from the vision frame to the autopilot frame
  Vec3 shift_{};
  std::optional<VisionEstimate> last_;
  std::deque<VisionEstimate> recent_;  // the last kLongS seconds
};

}  // namespace buzz
