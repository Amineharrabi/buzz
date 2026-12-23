#include "buzz/mission_script.hpp"

#include <sstream>
#include <stdexcept>

namespace buzz {

MissionScript::MissionScript(const std::string& text) {
  std::istringstream lines(text);
  std::string line;
  while (std::getline(lines, line, ';')) {
    std::istringstream words(line);
    std::string word;
    if (!(words >> word)) continue;
    Step step{};
    if (word == "launch") step.kind = Kind::kLaunch;
    else if (word == "home") step.kind = Kind::kHome;
    else if (word == "land") step.kind = Kind::kLand;
    else if (word == "hold" && words >> step.seconds) step.kind = Kind::kHold;
    else if (word == "go" && words >> step.goal.x >> step.goal.y >> step.goal.z) step.kind = Kind::kGo;
    else throw std::invalid_argument("unknown mission step: " + line);
    steps_.push_back(step);
  }
}

void MissionScript::update(double now_s, Navigator& navigator) {
  if (next_ >= steps_.size()) return;
  const Step& step = steps_[next_];
  const bool idle = navigator.phase() == NavPhase::kIdle;
  if (!started_) {
    switch (step.kind) {
      case Kind::kLaunch: started_ = navigator.launch(); break;
      case Kind::kGo: started_ = idle && navigator.go_to(step.goal); break;
      case Kind::kHold: started_ = idle; break;
      case Kind::kHome: started_ = idle && navigator.go_home(); break;
      case Kind::kLand: started_ = idle && navigator.land(); break;
    }
    started_s_ = now_s;
    return;
  }
  const bool finished = step.kind == Kind::kHold ? now_s - started_s_ >= step.seconds : idle;
  if (finished) {
    ++next_;
    started_ = false;
  }
}

}  // namespace buzz
