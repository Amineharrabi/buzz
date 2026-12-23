// Connects HoverMission to PX4. All decisions live in buzz_core; this file only moves data.
#include <cmath>
#include <fstream>
#include <limits>
#include <memory>
#include <string>

#include <buzz_msgs/msg/flight_status.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>

#include "buzz/hover_mission.hpp"

namespace {

using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleLandDetected;
using px4_msgs::msg::VehicleLocalPosition;
using px4_msgs::msg::VehicleStatus;

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr double kCommandPeriodS = 0.5;  // PX4 needs time to act before a request is repeated

class HoverNode : public rclcpp::Node {
 public:
  HoverNode() : Node("hover"), mission_(load_config()) {
    const auto log_path = declare_parameter<std::string>("event_log", "");
    if (!log_path.empty()) {
      log_.open(log_path);
      if (!log_) throw std::runtime_error("cannot write event log " + log_path);
    }
    const auto qos = rclcpp::QoS(5).best_effort();
    // PX4 appends _v<N> to a topic when that message definition has changed.
    status_sub_ = create_subscription<VehicleStatus>(
        "/fmu/out/vehicle_status_v" + std::to_string(VehicleStatus::MESSAGE_VERSION), qos,
        [this](VehicleStatus::ConstSharedPtr msg) {
          state_.armed = msg->arming_state == VehicleStatus::ARMING_STATE_ARMED;
          state_.offboard = msg->nav_state == VehicleStatus::NAVIGATION_STATE_OFFBOARD;
        });
    land_sub_ = create_subscription<VehicleLandDetected>(
        "/fmu/out/vehicle_land_detected", qos,
        [this](VehicleLandDetected::ConstSharedPtr msg) { state_.landed = msg->landed; });
    position_sub_ = create_subscription<VehicleLocalPosition>(
        "/fmu/out/vehicle_local_position_v" + std::to_string(VehicleLocalPosition::MESSAGE_VERSION), qos,
        [this](VehicleLocalPosition::ConstSharedPtr msg) { on_position(*msg); });
    mode_pub_ = create_publisher<OffboardControlMode>("/fmu/in/offboard_control_mode", qos);
    setpoint_pub_ = create_publisher<TrajectorySetpoint>("/fmu/in/trajectory_setpoint", qos);
    command_pub_ = create_publisher<VehicleCommand>("/fmu/in/vehicle_command", rclcpp::QoS(5));
    flight_pub_ = create_publisher<buzz_msgs::msg::FlightStatus>("/onboard/flight_status", 5);
  }

  bool succeeded() const { return mission_.phase() == buzz::HoverPhase::kDone; }

 private:
  buzz::HoverConfig load_config() {
    buzz::HoverConfig c;
    c.height_m = declare_parameter("height_m", c.height_m);
    c.hold_s = declare_parameter("hold_s", c.hold_s);
    return c;
  }

  void on_position(const VehicleLocalPosition& msg) {
    stamp_us_ = msg.timestamp;
    state_.time_s = static_cast<double>(msg.timestamp) * 1e-6;
    state_.position = buzz::swap_enu_ned({msg.x, msg.y, msg.z});
    state_.velocity = buzz::swap_enu_ned({msg.vx, msg.vy, msg.vz});
    state_.yaw = buzz::swap_yaw_enu_ned(msg.heading);
    state_.estimate_valid = msg.xy_valid && msg.z_valid && msg.v_xy_valid && msg.v_z_valid &&
                            msg.heading_good_for_control;
    act(mission_.update(state_));
  }

  void act(const buzz::HoverCommand& cmd) {
    if (cmd.stream_setpoint) publish_setpoint(cmd);
    const bool may_command = state_.time_s - last_command_s_ >= kCommandPeriodS;
    if (may_command && (cmd.request_offboard || cmd.request_arm || cmd.request_land)) {
      last_command_s_ = state_.time_s;
      if (cmd.request_offboard) send(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0F, 6.0F);
      if (cmd.request_arm) send(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0F);
      if (cmd.request_land) send(VehicleCommand::VEHICLE_CMD_NAV_LAND);
    }
    if (cmd.phase != last_phase_ || state_.time_s - last_status_s_ >= 0.2) publish_status(cmd);
    if (cmd.phase != last_phase_) {
      last_phase_ = cmd.phase;
      log_event(cmd);
    }
    if (cmd.phase == buzz::HoverPhase::kDone || cmd.phase == buzz::HoverPhase::kAborted) rclcpp::shutdown();
  }

  void publish_setpoint(const buzz::HoverCommand& cmd) {
    OffboardControlMode mode;
    mode.timestamp = stamp_us_;
    mode.position = true;
    mode_pub_->publish(mode);
    const auto ned = buzz::swap_enu_ned(cmd.target);
    TrajectorySetpoint sp;
    sp.timestamp = stamp_us_;
    sp.position = {static_cast<float>(ned.x), static_cast<float>(ned.y), static_cast<float>(ned.z)};
    sp.velocity = {kNaN, kNaN, kNaN};
    sp.acceleration = {kNaN, kNaN, kNaN};
    sp.jerk = {kNaN, kNaN, kNaN};
    sp.yaw = static_cast<float>(buzz::swap_yaw_enu_ned(cmd.yaw));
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

  void publish_status(const buzz::HoverCommand& cmd) {
    last_status_s_ = state_.time_s;
    buzz_msgs::msg::FlightStatus msg;
    msg.time_s = state_.time_s;
    msg.behaviour = "hover";
    msg.phase = std::string(buzz::to_string(cmd.phase));
    msg.reason = std::string(cmd.reason);
    msg.position = {state_.position.x, state_.position.y, state_.position.z};
    msg.target = {cmd.target.x, cmd.target.y, cmd.target.z};
    msg.estimate_valid = state_.estimate_valid;
    msg.armed = state_.armed;
    flight_pub_->publish(msg);
  }

  void log_event(const buzz::HoverCommand& cmd) {
    const auto phase = std::string(buzz::to_string(cmd.phase));
    const auto hold = mission_.hold_point();
    RCLCPP_INFO(get_logger(), "t=%.2f phase=%s z=%.2f %s", state_.time_s, phase.c_str(), state_.position.z,
                std::string(cmd.reason).c_str());
    if (!log_) return;
    log_ << "{\"time_s\":" << state_.time_s << ",\"phase\":\"" << phase << "\",\"reason\":\"" << cmd.reason
         << "\",\"hold_point\":[" << hold.x << "," << hold.y << "," << hold.z << "]}" << std::endl;
  }

  buzz::HoverMission mission_;
  buzz::VehicleState state_{};
  std::ofstream log_;
  uint64_t stamp_us_{0};
  double last_command_s_{-1.0};
  double last_status_s_{-1.0};
  buzz::HoverPhase last_phase_{buzz::HoverPhase::kAborted};
  rclcpp::Subscription<VehicleStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<VehicleLandDetected>::SharedPtr land_sub_;
  rclcpp::Subscription<VehicleLocalPosition>::SharedPtr position_sub_;
  rclcpp::Publisher<OffboardControlMode>::SharedPtr mode_pub_;
  rclcpp::Publisher<TrajectorySetpoint>::SharedPtr setpoint_pub_;
  rclcpp::Publisher<VehicleCommand>::SharedPtr command_pub_;
  rclcpp::Publisher<buzz_msgs::msg::FlightStatus>::SharedPtr flight_pub_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<HoverNode>();
  rclcpp::spin(node);
  return node->succeeded() ? 0 : 1;
}
