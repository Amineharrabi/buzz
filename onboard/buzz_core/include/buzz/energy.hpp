// How much energy is left, and how much the way home takes. The drone turns back while it can still get home with
// margin, and nobody can overrule that.
#pragma once

namespace buzz {

struct EnergyConfig {
  double capacity_j{12600.0};     // a full battery, 3.5 Wh
  double floor_share{0.20};       // emptier than this the battery suffers and its voltage collapses. Never planned with
  double gauge_error{0.02};       // the gauge may show this much more than there is
  double landing_s{12.0};         // from giving up to standing on the floor
  double empty_share{0.08};       // from here on the motors may stop at any moment
  double assumed_power_w{27.0};   // hovering, until it has been measured
  double pace_s_per_m{3.5};       // the slowest of 26 measured trips home. The typical one took 2.8
  double fixed_s{30.0};           // landing takes 7 s, the rest is for stops on the way
  double safety{1.25};            // for detours, a worn battery and a gauge that is a few percent off
  double settle_s{10.0};          // time over which the measured power is averaged
};

class EnergyModel {
 public:
  explicit EnergyModel(EnergyConfig config = {}) : config_(config) {}

  // A reading of the battery gauge: electrical power, and charge from 0 to 1.
  void measure(double time_s, double power_w, double charge);

  // From here on the clock counts, even if the gauge falls silent or there is none.
  void take_off(double now_s);

  double charge(double now_s) const;    // 0 to 1, estimated forward from the last reading
  double usable_j(double now_s) const;  // surely above the floor, negative below it
  double needed_j(double metres_home) const;
  bool must_go_home(double now_s, double metres_home) const { return usable_j(now_s) <= needed_j(metres_home); }
  // Any later, and landing right here would use what must never be used.
  bool must_land(double now_s) const { return usable_j(now_s) <= config_.landing_s * power_w(); }
  bool empty(double now_s) const { return charge(now_s) <= config_.empty_share; }
  // How long the drone could go on hovering here before it has to go home.
  double seconds_left(double now_s, double metres_home) const;
  double power_w() const;

 private:
  EnergyConfig config_;
  double charge_{1.0};
  double measured_s_{-1.0};  // time of charge_
  double power_w_{0.0};
  bool flying_{false};
};

}  // namespace buzz
