// A fixed list of steps for tests, such as "launch; go 3 1 1.2; hold 5; home".
// In normal use the requests come from the operator or the exploration planner instead.
#pragma once

#include <string>
#include <vector>

#include "buzz/navigator.hpp"

namespace buzz {

class MissionScript {
 public:
  explicit MissionScript(const std::string& text);

  // Issues the next request once the previous step is finished. Call after every Navigator::update.
  void update(double now_s, Navigator& navigator);

 private:
  enum class Kind { kLaunch, kGo, kHold, kHome, kLand };
  struct Step {
    Kind kind;
    Vec3 goal{};
    double seconds{0.0};
  };
  std::vector<Step> steps_;
  std::size_t next_{0};
  bool started_{false};
  double started_s_{0.0};
};

}  // namespace buzz
