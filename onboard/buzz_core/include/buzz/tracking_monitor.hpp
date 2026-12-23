// Decides whether the drone can trust its position. Runs on every estimate and on every clock tick,
// so it also notices when estimates simply stop.
#pragma once

#include <string_view>

namespace buzz {

// Shaky positions are about half as precise as good ones, but still right. Lost ones may be anything.
enum class Trust { kGood, kShaky, kLost };

std::string_view to_string(Trust trust);

struct TrackingInput {
  bool matched_enough{false};   // the estimator tied this frame to its map
  bool barely_matched{false};   // some matches, but few
  double position_jump_m{0.0};  // against what the last speed predicted
  bool disagrees{false};        // with the flow and range sensors
  bool on_floor{false};         // back on the floor, where the cameras see nothing useful
};

struct MonitorConfig {
  double silent_s{0.6};       // newest estimate older than this means lost. PX4 gives up at about the same point
  double weak_s{0.6};         // weak matching for this long means shaky
  double lost_s{0.4};         // no matching for this long means lost
  double max_jump_m{0.25};    // a jump this large means lost at once
  double recover_s{1.0};      // good for this long before it is trusted again
  double recover_weak_s{2.0}; // weak but steady for this long is enough to be called shaky
};

class TrackingMonitor {
 public:
  explicit TrackingMonitor(MonitorConfig config = {}) : config_(config) {}

  Trust on_estimate(double now_s, const TrackingInput& input);
  Trust on_tick(double now_s);
  Trust trust() const { return trust_; }
  // What caused the last loss: "silence", "a jump", "disagreement", "touchdown" or "no matches".
  std::string_view cause() const { return cause_; }

 private:
  void settle(double now_s, Trust seen);

  MonitorConfig config_;
  std::string_view cause_{"start"};
  Trust trust_{Trust::kLost};  // nothing is trusted until it has proven itself
  double last_estimate_s_{-1.0};
  double weak_since_s_{-1.0};
  double lost_since_s_{-1.0};
  double good_since_s_{-1.0};
  double usable_since_s_{-1.0};
};

}  // namespace buzz
