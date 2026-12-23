// How far the drone has moved according to its downward flow and range sensors. They know nothing about the
// cameras, so they can tell when visual odometry returns from a loss with a wrong idea of its own speed.
#pragma once

#include <deque>
#include <optional>

#include "buzz/frames.hpp"

namespace buzz {

// One reading in PX4's axes and signs: angles in radians over one period, x forward and y right.
struct FlowReading {
  double time_s{0.0};
  double period_s{0.0};
  double flow_x{0.0}, flow_y{0.0};
  double turn_x{0.0}, turn_y{0.0}, turn_z{0.0};  // from the gyro, over the same period
  int quality{0};
};

class FlowWitness {
 public:
  void on_range(double time_s, double metres);  // anything but a positive number means nothing was seen
  void on_flow(const FlowReading& reading);

  // Height above whatever is below, or 0 if that is not known at this moment.
  double height(double time_s) const;

  // Level movement between two moments, with x along the nose at the later one and y to the left.
  // Empty if the sensors did not see the ground all the time.
  std::optional<Vec3> moved(double from_s, double to_s) const;

  // True if the sensors have seen the ground for the last moment without a gap.
  bool works(double now_s) const { return moved(now_s - 0.3, now_s).has_value(); }

 private:
  struct Entry {
    double time_s, x, y, heading;
  };
  const Entry* near(double time_s) const;

  std::deque<Entry> track_;  // broken off and started again whenever a sensor sees nothing
  double range_m_{0.0};
  double range_time_s_{-1.0};
};

}  // namespace buzz
