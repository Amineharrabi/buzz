// Connects the Navigator to PX4 and the depth camera. All decisions live in buzz_core; this file only moves data.
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <string>

#include <buzz_msgs/msg/flight_status.hpp>
#include <buzz_msgs/msg/marker.hpp>
#include <buzz_msgs/msg/operator.hpp>
#include <buzz_msgs/msg/pilot_request.hpp>
#include <buzz_msgs/msg/scan.hpp>
#include <buzz_msgs/msg/vision_status.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/float32.hpp>

#include "buzz/depth_rays.hpp"
#include "buzz/mission_script.hpp"
#include "buzz/navigator.hpp"
#include "buzz/scan_picker.hpp"
#include "buzz/warm_spots.hpp"
#include "px4.hpp"

namespace {

using buzz_msgs::msg::PilotRequest;
using buzz_msgs::msg::VisionStatus;
using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleLandDetected;
using px4_msgs::msg::VehicleLocalPosition;
using px4_msgs::msg::VehicleOdometry;
using px4_msgs::msg::VehicleStatus;
using sensor_msgs::msg::BatteryState;
using sensor_msgs::msg::Image;

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr double kCommandPeriodS = 0.5;  // PX4 needs time to act before a request is repeated
constexpr double kStopPeriodS = 0.05;    // in the dock every moment with running motors counts
constexpr float kEvenIfFlying = 21196.0F;  // PX4's number for stopping without its own check that the drone has landed
constexpr double kVisionSilenceS = 0.5;

std::array<float, 3> to_float(const buzz::Vec3& v) { return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)}; }

class PilotNode : public rclcpp::Node {
 public:
  PilotNode() : Node("pilot"), script_(declare_parameter<std::string>("mission", "")), navigator_(load_config()) {
    // Without cameras there is no vision to watch, only the simulator's own position. Used for control tests.
    needs_vision_ = declare_parameter("needs_vision", true);
    camera_.hfov = declare_parameter("depth_hfov", camera_.hfov);
    camera_.max_range = declare_parameter("depth_range", camera_.max_range);
    const auto log_path = declare_parameter<std::string>("event_log", "");
    if (!log_path.empty()) {
      log_.open(log_path);
      if (!log_) throw std::runtime_error("cannot write event log " + log_path);
    }
    const auto track_path = declare_parameter<std::string>("track_log", "");
    if (!track_path.empty()) {
      track_.open(track_path);
      track_ << "time_s,x,y,z,yaw,trust,lamp,brightness,vision_ms,avoid_ms,planning_ms,flow_works,position_valid,charge,way_home_m,seconds_left,map_x,map_y,map_z\n";
      plans_.open(track_path.substr(0, track_path.rfind('/') + 1) + "plans.csv");
      plans_ << "time_s,result,cells,panes,bumps,on_trail,path\n";
      docks_.open(track_path.substr(0, track_path.rfind('/') + 1) + "docking.csv");
      docks_ << "time_s,dock_phase,ahead,left,up,want_ahead,want_left,want_up,vx,vy,vz,sigma_m,sees,reason\n";
    }
    const auto qos = buzz_onboard::px4_qos();
    status_sub_ = create_subscription<VehicleStatus>(
        buzz_onboard::versioned<VehicleStatus>("/fmu/out/vehicle_status"), qos, [this](VehicleStatus::ConstSharedPtr msg) {
          state_.armed = msg->arming_state == VehicleStatus::ARMING_STATE_ARMED;
          state_.offboard = msg->nav_state == VehicleStatus::NAVIGATION_STATE_OFFBOARD;
        });
    land_sub_ = create_subscription<VehicleLandDetected>(
        "/fmu/out/vehicle_land_detected", qos, [this](VehicleLandDetected::ConstSharedPtr msg) { state_.landed = msg->landed; });
    odometry_sub_ = create_subscription<VehicleOdometry>(
        buzz_onboard::versioned<VehicleOdometry>("/fmu/out/vehicle_odometry"), qos, [this](VehicleOdometry::ConstSharedPtr msg) {
          history_.add(static_cast<double>(msg->timestamp_sample) * 1e-6, buzz_onboard::pose_enu(*msg));
        });
    position_sub_ = create_subscription<VehicleLocalPosition>(
        buzz_onboard::versioned<VehicleLocalPosition>("/fmu/out/vehicle_local_position"), qos,
        [this](VehicleLocalPosition::ConstSharedPtr msg) { on_position(*msg); });
    vision_sub_ = create_subscription<VisionStatus>("/onboard/vision", 5, [this](VisionStatus::ConstSharedPtr msg) { on_vision(*msg); });
    depth_sub_ = create_subscription<Image>("/drone/tof", rclcpp::QoS(1).best_effort(), [this](Image::ConstSharedPtr msg) { on_depth(*msg); });
    thermal_sub_ = create_subscription<Image>("/drone/thermal", rclcpp::QoS(1).best_effort(), [this](Image::ConstSharedPtr msg) { on_thermal(*msg); });
    battery_sub_ = create_subscription<BatteryState>("/drone/battery", rclcpp::QoS(5).best_effort(), [this](BatteryState::ConstSharedPtr msg) {
      navigator_.see_battery(buzz_onboard::seconds(msg->header.stamp), static_cast<double>(msg->voltage) * -static_cast<double>(msg->current), msg->percentage);
    });
    operator_sub_ = create_subscription<buzz_msgs::msg::Operator>("/onboard/operator", 5, [this](buzz_msgs::msg::Operator::ConstSharedPtr msg) { on_operator(*msg); });
    marker_sub_ = create_subscription<buzz_msgs::msg::Marker>("/onboard/marker", 10, [this](buzz_msgs::msg::Marker::ConstSharedPtr msg) { on_marker(*msg); });
    request_sub_ = create_subscription<PilotRequest>("/onboard/request", 5, [this](PilotRequest::ConstSharedPtr msg) { on_request(*msg); });
    mode_pub_ = create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", qos);
    setpoint_pub_ = create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", qos);
    command_pub_ = create_publisher<VehicleCommand>("/fmu/in/vehicle_command", rclcpp::QoS(5));
    lamp_pub_ = create_publisher<std_msgs::msg::Float32>("/drone/lamp", 1);
    flight_pub_ = create_publisher<buzz_msgs::msg::FlightStatus>("/onboard/flight_status", 5);
    scan_pub_ = create_publisher<buzz_msgs::msg::Scan>("/onboard/scan", rclcpp::QoS(50).reliable());
  }

  bool succeeded() const { return navigator_.phase() == buzz::NavPhase::kDone; }

 private:
  buzz::NavConfig load_config() {
    buzz::NavConfig c;
    c.height_m = declare_parameter("height_m", c.height_m);
    c.cruise_speed = declare_parameter("cruise_speed", c.cruise_speed);
    c.dock_height_m = declare_parameter("dock_height_m", c.dock_height_m);
    return c;
  }

  void on_vision(const VisionStatus& msg) {
    vision_time_s_ = msg.time_s;
    vision_ms_ = msg.latency_ms;
    brightness_ = msg.brightness;
    vision_ = msg.trust == "good" ? buzz::Trust::kGood : msg.trust == "shaky" ? buzz::Trust::kShaky : buzz::Trust::kLost;
    state_.flow_works = msg.flow_works;
    navigator_.see_brightness(msg.brightness);
    if (const double slid = msg.slid_m - slid_m_; slid > 0.0) {
      slid_m_ = msg.slid_m;
      navigator_.see_slide(slid);
      scans_.see_slide(slid);
    }
  }

  // Every message proves that the station is there. Requests are carried out once, and never out of order.
  void on_request(const PilotRequest& msg) {
    navigator_.hear_station(state_.time_s);
    if (msg.kind == PilotRequest::HEARTBEAT || (msg.id != 0 && msg.id <= request_id_)) return;
    bool accepted = false;
    switch (msg.kind) {
      case PilotRequest::LAUNCH: accepted = navigator_.launch(); break;
      case PilotRequest::GO_TO: accepted = navigator_.fly_to({msg.goal[0], msg.goal[1], msg.goal[2]}, msg.yaw); break;
      case PilotRequest::GO_HOME: accepted = navigator_.go_home(); break;
      case PilotRequest::LAND: accepted = navigator_.land(); break;
      case PilotRequest::RESUME: accepted = navigator_.resume(); break;
      default: break;
    }
    if (msg.id != 0) request_id_ = msg.id;
    accepted_ = accepted;
    last_status_s_ = -1.0;  // answer at once
    if (!accepted) RCLCPP_WARN(get_logger(), "refused request %d in phase %s", msg.kind, std::string(buzz::to_string(navigator_.phase())).c_str());
  }

  void on_operator(const buzz_msgs::msg::Operator& msg) {
    const auto place = [](const auto& v, std::size_t i) { return buzz::Vec3{v[i], v[i + 1], v[i + 2]}; };
    navigator_.see_operator({msg.time_s, place(msg.position, 0), msg.yaw, place(msg.velocity, 0), msg.sigma_m, msg.standing});
    for (std::size_t i = 0; i + 2 < msg.steps.size(); i += 3) navigator_.see_step(msg.first_step + static_cast<std::uint32_t>(i / 3), place(msg.steps, i));
  }

  void on_marker(const buzz_msgs::msg::Marker& msg) {
    const auto pose = history_.at(msg.time_s);
    if (!pose || !buzz::is_finite(pose->position)) return;
    buzz::VehicleState then = state_;
    then.time_s = msg.time_s;
    then.position = pose->position;
    then.yaw = buzz::yaw_of(pose->attitude);
    // The drone leans a little. The docking logic thinks level, so the marker is turned by the lean here.
    const buzz::Quaternion lean = buzz::multiply(buzz::from_yaw(-then.yaw), pose->attitude);
    const buzz::Quaternion seen{msg.attitude[0], msg.attitude[1], msg.attitude[2], msg.attitude[3]};
    navigator_.see_marker({msg.time_s, msg.id, buzz::rotate(lean, {msg.position[0], msg.position[1], msg.position[2]}), buzz::multiply(lean, seen)}, then);
  }

  void on_depth(const Image& msg) {
    const auto started = std::chrono::steady_clock::now();
    const double taken_s = buzz_onboard::seconds(msg.header.stamp);
    const auto pose = history_.at(taken_s);
    if (!pose || !buzz::is_finite(pose->position) || msg.encoding != "32FC1") return;
    camera_.width = static_cast<int>(msg.width);
    camera_.height = static_cast<int>(msg.height);
    depth_.resize(msg.data.size() / sizeof(float));
    std::memcpy(depth_.data(), msg.data.data(), depth_.size() * sizeof(float));
    const auto seen = buzz::make_rays(camera_, depth_, *pose);
    navigator_.see(seen.origin, seen.rays, seen.dusty);
    act();
    avoid_ms_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
    if (state_.armed && !state_.landed) share(taken_s, *pose, seen.dusty);
  }

  void on_thermal(const Image& msg) {
    const double taken_s = buzz_onboard::seconds(msg.header.stamp);
    const auto pose = history_.at(taken_s);
    if (!pose || msg.encoding != "mono16") return;
    thermal_.time_s = taken_s;
    thermal_.attitude = pose->attitude;
    thermal_.width = static_cast<int>(msg.width);
    thermal_.height = static_cast<int>(msg.height);
    thermal_.warmth.resize(msg.data.size() / sizeof(std::uint16_t));
    std::memcpy(thermal_.warmth.data(), msg.data.data(), thermal_.warmth.size() * sizeof(std::uint16_t));
  }

  // For the map on the station. The drone itself does not need it.
  void share(double taken_s, const buzz::Pose& pose, bool dusty) {
    const auto scan = scans_.offer(taken_s, pose, camera_, depth_, dusty, trust_);
    if (!scan) return;
    buzz_msgs::msg::Scan msg;
    msg.seq = scan->seq;
    msg.time_s = scan->time_s;
    msg.position = {pose.position.x, pose.position.y, pose.position.z};
    msg.attitude = {pose.attitude.w, pose.attitude.x, pose.attitude.y, pose.attitude.z};
    msg.drift_m = static_cast<float>(scan->drift_m);
    const auto own = navigator_.fix().to_map(pose.position);
    msg.own_map = {own.x, own.y, own.z};
    msg.depth = scan->depth;
    msg.width = static_cast<std::uint16_t>(buzz::ScanConfig{}.width);
    msg.warm = warm_spots_.find(thermal_, *scan, camera_, depth_);
    scan_pub_->publish(msg);
  }

  void on_position(const VehicleLocalPosition& msg) {
    stamp_us_ = msg.timestamp;
    state_.time_s = static_cast<double>(msg.timestamp) * 1e-6;
    state_.position = buzz::swap_enu_ned(buzz::Vec3{msg.x, msg.y, msg.z});
    state_.velocity = buzz::swap_enu_ned(buzz::Vec3{msg.vx, msg.vy, msg.vz});
    state_.yaw = buzz::swap_yaw_enu_ned(msg.heading);
    state_.estimate_valid = msg.xy_valid && msg.z_valid && msg.v_xy_valid && msg.v_z_valid && msg.heading_good_for_control;
    act();
  }

  void act() {
    trust_ = !needs_vision_ ? buzz::Trust::kGood : state_.time_s - vision_time_s_ > kVisionSilenceS ? buzz::Trust::kLost : vision_;
    const auto cmd = navigator_.update(state_, trust_);
    script_.update(state_.time_s, navigator_);
    if (cmd.stream_setpoint) publish_setpoint(cmd);
    const bool may_command = state_.time_s - last_command_s_ >= kCommandPeriodS;
    if (cmd.request_stop && state_.time_s - last_stop_s_ >= kStopPeriodS) {
      last_stop_s_ = state_.time_s;
      send(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0F, kEvenIfFlying);
    }
    if (may_command && (cmd.request_offboard || cmd.request_arm || cmd.request_land)) {
      last_command_s_ = state_.time_s;
      if (cmd.request_offboard) send(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0F, 6.0F);
      if (cmd.request_arm) send(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0F);
      if (cmd.request_land) send(VehicleCommand::VEHICLE_CMD_NAV_LAND);
    }
    if (std::abs(cmd.lamp - last_lamp_) > 0.05 || (cmd.lamp != last_lamp_ && (cmd.lamp == 0.0 || cmd.lamp == 1.0))) {
      last_lamp_ = cmd.lamp;
      std_msgs::msg::Float32 lamp;
      lamp.data = static_cast<float>(cmd.lamp);
      lamp_pub_->publish(lamp);
    }
    const auto result = navigator_.goal_result();
    const auto cause = navigator_.home_cause();
    const auto dock = dock_phase(cmd);
    const bool changed = cmd.phase != last_phase_ || result != last_result_ || trust_ != last_trust_ || cause != last_cause_ || dock != last_dock_;
    if (changed || state_.time_s - last_status_s_ >= 0.2) publish_status(cmd);
    if (track_.is_open() && state_.time_s - last_track_s_ >= 0.1) log_track(cmd);
    if (changed) {
      last_phase_ = cmd.phase;
      last_result_ = result;
      last_cause_ = cause;
      last_trust_ = trust_;
      last_dock_ = dock;
      log_event(cmd);
    }
    if (cmd.phase == buzz::NavPhase::kDone || cmd.phase == buzz::NavPhase::kAborted) rclcpp::shutdown();
  }

  void publish_setpoint(const buzz::NavCommand& cmd) {
    OffboardControlMode mode;
    mode.timestamp = stamp_us_;
    mode.position = !cmd.velocity_only;
    mode.velocity = cmd.velocity_only;
    mode_pub_->publish(mode);
    TrajectorySetpoint sp;
    sp.timestamp = stamp_us_;
    sp.position = cmd.velocity_only ? std::array<float, 3>{kNaN, kNaN, kNaN} : to_float(buzz::swap_enu_ned(cmd.reference.position));
    // Also without a position: zero nearly always, but in front of the operator's chest the drone first moves away from it.
    sp.velocity = to_float(buzz::swap_enu_ned(cmd.reference.velocity));
    sp.acceleration = {kNaN, kNaN, kNaN};
    sp.jerk = {kNaN, kNaN, kNaN};
    sp.yaw = static_cast<float>(buzz::swap_yaw_enu_ned(cmd.reference.yaw));
    sp.yawspeed = kNaN;
    setpoint_pub_->publish(sp);
  }

  // Unused parameters stay zero: PX4 v1.18 rejects commands that fill parameters they do not use.
  void send(uint32_t command, float param1 = 0.0F, float param2 = 0.0F) {
    VehicleCommand msg;
    msg.timestamp = stamp_us_;
    msg.command = command;
    msg.param1 = param1;
    msg.param2 = param2;
    msg.target_system = 1;
    msg.target_component = 1;
    msg.source_system = 1;
    msg.source_component = 1;
    msg.from_external = true;
    command_pub_->publish(msg);
  }

  void publish_status(const buzz::NavCommand& cmd) {
    last_status_s_ = state_.time_s;
    const auto& target = cmd.reference.position;
    buzz_msgs::msg::FlightStatus msg;
    msg.time_s = state_.time_s;
    msg.phase = std::string(buzz::to_string(cmd.phase));
    msg.goal_result = std::string(buzz::to_string(navigator_.goal_result()));
    msg.trust = std::string(buzz::to_string(trust_));
    msg.reason = std::string(cmd.reason);
    msg.home_cause = std::string(buzz::to_string(navigator_.home_cause()));
    msg.request_id = request_id_;
    msg.accepted = accepted_;
    msg.charge = navigator_.charge();
    msg.way_home_m = navigator_.way_home_m();
    msg.next_step = navigator_.next_step();
    msg.dock_phase = dock_phase(cmd);
    msg.seconds_left = navigator_.seconds_left();
    msg.position = {state_.position.x, state_.position.y, state_.position.z};
    msg.target = {target.x, target.y, target.z};
    msg.yaw = state_.yaw;
    msg.lamp = cmd.lamp;
    msg.planning_ms = navigator_.planning_ms();
    msg.avoid_ms = avoid_ms_;
    msg.estimate_valid = state_.estimate_valid;
    msg.armed = state_.armed;
    flight_pub_->publish(msg);
  }

  void log_track(const buzz::NavCommand& cmd) {
    last_track_s_ = state_.time_s;
    log_plan();
    log_docking(cmd);
    const auto& p = state_.position;
    const auto on_map = navigator_.fix().to_map(p);  // corrected on the drone's own map
    track_ << std::fixed << std::setprecision(4) << state_.time_s << ',' << p.x << ',' << p.y << ',' << p.z << ',' << state_.yaw << ','
           << buzz::to_string(trust_) << ',' << cmd.lamp << ',' << brightness_ << ',' << vision_ms_ << ',' << avoid_ms_ << ','
           << navigator_.planning_ms() << ',' << state_.flow_works << ',' << state_.estimate_valid << ','
           << navigator_.charge() << ',' << navigator_.way_home_m() << ',' << navigator_.seconds_left() << ','
           << on_map.x << ',' << on_map.y << ',' << on_map.z << '\n' << std::flush;
  }

  // In the frame of the dock, to see afterwards why it did or did not get into its seat.
  void log_docking(const buzz::NavCommand& cmd) {
    if (!docks_ || cmd.phase != buzz::NavPhase::kDocking) return;
    const auto& d = navigator_.docking();
    const auto at = d.offset(), want = d.wanted();
    const auto& v = state_.velocity;
    docks_ << std::fixed << std::setprecision(4) << state_.time_s << ',' << buzz::to_string(d.phase()) << ',' << at.x << ',' << at.y << ',' << at.z << ',' << want.x << ',' << want.y << ','
           << want.z << ',' << v.x << ',' << v.y << ',' << v.z << ',' << d.sigma_m() << ',' << d.sees_dock() << ',' << d.reason() << '\n' << std::flush;
  }

  // Every search and the path flown after it, to see afterwards why the drone went where it went.
  void log_plan() {
    const int stage = navigator_.searches() + 1000000 * navigator_.on_trail();
    if (stage == last_plan_) return;
    last_plan_ = stage;
    plans_ << std::fixed << std::setprecision(2) << state_.time_s << ',' << buzz::to_string(navigator_.last_search()) << ',' << navigator_.cells_searched() << ',' << navigator_.panes() << ',' << navigator_.bumps() << ',' << navigator_.on_trail() << ',';
    for (const auto& p : navigator_.path()) plans_ << p.x << ' ' << p.y << ' ' << p.z << ';';
    plans_ << '\n' << std::flush;
  }

  // Empty while docking has nothing to do with the flight.
  std::string dock_phase(const buzz::NavCommand& cmd) const {
    return cmd.phase == buzz::NavPhase::kDocking || navigator_.docked() ? std::string(buzz::to_string(navigator_.dock_phase())) : "";
  }

  void log_event(const buzz::NavCommand& cmd) {
    const auto phase = std::string(buzz::to_string(cmd.phase));
    const auto result = std::string(buzz::to_string(navigator_.goal_result()));
    const auto trust = std::string(buzz::to_string(trust_));
    const auto& p = state_.position;
    RCLCPP_INFO(get_logger(), "t=%.2f %s goal=%s vision=%s at %.2f %.2f %.2f %s", state_.time_s, phase.c_str(), result.c_str(), trust.c_str(),
                p.x, p.y, p.z, std::string(cmd.reason).c_str());
    if (!log_) return;
    log_ << "{\"time_s\":" << state_.time_s << ",\"phase\":\"" << phase << "\",\"dock_phase\":\"" << dock_phase(cmd) << "\",\"goal\":\"" << result << "\",\"trust\":\"" << trust
         << "\",\"lamp\":" << cmd.lamp << ",\"home_cause\":\"" << buzz::to_string(navigator_.home_cause()) << "\",\"charge\":" << navigator_.charge() << ",\"reason\":\"" << cmd.reason << "\",\"position\":[" << p.x << "," << p.y << "," << p.z << "]}" << std::endl;
  }

  buzz::MissionScript script_;
  buzz::Navigator navigator_;
  buzz::DepthCamera camera_{};
  buzz::ScanPicker scans_{};
  buzz::WarmSpots warm_spots_{};
  buzz::ThermalPicture thermal_{};
  buzz::PoseHistory history_;
  buzz::VehicleState state_{};
  std::vector<float> depth_;
  std::ofstream log_, track_, plans_, docks_;
  int last_plan_{0};
  bool needs_vision_{true};
  buzz::Trust vision_{buzz::Trust::kLost}, trust_{buzz::Trust::kLost}, last_trust_{buzz::Trust::kLost};
  double vision_time_s_{-1.0};
  uint64_t stamp_us_{0};
  double last_command_s_{-1.0}, last_stop_s_{-1.0}, last_status_s_{-1.0}, last_lamp_{0.0}, last_track_s_{-1.0};
  double avoid_ms_{0.0}, vision_ms_{0.0}, brightness_{0.0}, slid_m_{0.0};
  buzz::NavPhase last_phase_{buzz::NavPhase::kAborted};
  std::string last_dock_;
  buzz::GoalResult last_result_{buzz::GoalResult::kNone};
  buzz::HomeCause last_cause_{buzz::HomeCause::kNone};
  uint32_t request_id_{0};  // the newest one answered
  bool accepted_{false};
  rclcpp::Subscription<VehicleStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<VehicleLandDetected>::SharedPtr land_sub_;
  rclcpp::Subscription<VehicleOdometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<VehicleLocalPosition>::SharedPtr position_sub_;
  rclcpp::Subscription<VisionStatus>::SharedPtr vision_sub_;
  rclcpp::Subscription<Image>::SharedPtr depth_sub_, thermal_sub_;
  rclcpp::Subscription<BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<PilotRequest>::SharedPtr request_sub_;
  rclcpp::Subscription<buzz_msgs::msg::Operator>::SharedPtr operator_sub_;
  rclcpp::Subscription<buzz_msgs::msg::Marker>::SharedPtr marker_sub_;
  rclcpp::Publisher<OffboardControlMode>::SharedPtr mode_pub_;
  rclcpp::Publisher<TrajectorySetpoint>::SharedPtr setpoint_pub_;
  rclcpp::Publisher<VehicleCommand>::SharedPtr command_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr lamp_pub_;
  rclcpp::Publisher<buzz_msgs::msg::FlightStatus>::SharedPtr flight_pub_;
  rclcpp::Publisher<buzz_msgs::msg::Scan>::SharedPtr scan_pub_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<PilotNode>();
  rclcpp::spin(node);
  return node->succeeded() ? 0 : 1;
}
