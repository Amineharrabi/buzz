// Translates between the drone's own messages and interfaces/link.proto, which the station speaks.
// It runs on its own: without it, or without a station, the drone flies all the same.
#include <fstream>
#include <limits>
#include <memory>
#include <string>

#include <buzz_msgs/msg/flight_status.hpp>
#include <buzz_msgs/msg/pilot_request.hpp>
#include <buzz_msgs/msg/scan.hpp>
#include <rclcpp/rclcpp.hpp>

#include "link.pb.h"
#include "link_server.hpp"

namespace {

using FlightStatus = buzz_msgs::msg::FlightStatus;
using PilotRequest = buzz_msgs::msg::PilotRequest;
using ScanMsg = buzz_msgs::msg::Scan;

constexpr double kStatusPeriodS = 0.5;

class LinkNode : public rclcpp::Node {
 public:
  LinkNode()
      : Node("link"),
        request_pub_(create_publisher<PilotRequest>("/onboard/request", 5)),
        server_(static_cast<std::uint16_t>(declare_parameter("port", 5600)), [this](const std::string& message) { on_station(message); }) {
    const auto record = declare_parameter<std::string>("record", "");
    if (!record.empty()) record_.open(record, std::ios::binary);
    scan_sub_ = create_subscription<ScanMsg>("/onboard/scan", rclcpp::QoS(50).reliable(), [this](ScanMsg::ConstSharedPtr msg) { on_scan(*msg); });
    status_sub_ = create_subscription<FlightStatus>("/onboard/flight_status", 5, [this](FlightStatus::ConstSharedPtr msg) { on_status(*msg); });
  }

 private:
  void on_station(const std::string& message) {
    buzz::link::ToDrone in;
    if (!in.ParseFromString(message) || !in.has_request()) return;
    const auto& request = in.request();
    PilotRequest msg;
    msg.id = request.id();
    msg.kind = static_cast<std::uint8_t>(request.kind());
    msg.goal = {request.goal().x(), request.goal().y(), request.goal().z()};
    msg.yaw = request.has_yaw() ? static_cast<double>(request.yaw()) : std::numeric_limits<double>::quiet_NaN();
    request_pub_->publish(msg);
  }

  void on_scan(const ScanMsg& msg) {
    buzz::link::ToStation out;
    auto& scan = *out.mutable_scan();
    scan.set_seq(msg.seq);
    scan.set_time_s(msg.time_s);
    scan.mutable_position()->set_x(static_cast<float>(msg.position[0]));
    scan.mutable_position()->set_y(static_cast<float>(msg.position[1]));
    scan.mutable_position()->set_z(static_cast<float>(msg.position[2]));
    scan.mutable_attitude()->set_w(static_cast<float>(msg.attitude[0]));
    scan.mutable_attitude()->set_x(static_cast<float>(msg.attitude[1]));
    scan.mutable_attitude()->set_y(static_cast<float>(msg.attitude[2]));
    scan.mutable_attitude()->set_z(static_cast<float>(msg.attitude[3]));
    scan.set_drift_m(msg.drift_m);
    scan.mutable_own_map()->set_x(static_cast<float>(msg.own_map[0]));
    scan.mutable_own_map()->set_y(static_cast<float>(msg.own_map[1]));
    scan.mutable_own_map()->set_z(static_cast<float>(msg.own_map[2]));
    scan.set_depth(msg.depth.data(), msg.depth.size());
    server_.add_scan(record(out));
  }

  void on_status(const FlightStatus& msg) {
    const std::string now = msg.phase + msg.goal_result + msg.trust + msg.home_cause + std::to_string(msg.request_id);
    if (now == last_ && msg.time_s - last_s_ < kStatusPeriodS) return;
    last_ = now;
    last_s_ = msg.time_s;
    buzz::link::ToStation out;
    auto& status = *out.mutable_status();
    status.set_time_s(msg.time_s);
    status.set_phase(msg.phase);
    status.set_goal_result(msg.goal_result);
    status.set_trust(msg.trust);
    status.set_reason(msg.reason);
    status.mutable_position()->set_x(static_cast<float>(msg.position[0]));
    status.mutable_position()->set_y(static_cast<float>(msg.position[1]));
    status.mutable_position()->set_z(static_cast<float>(msg.position[2]));
    status.set_yaw(static_cast<float>(msg.yaw));
    status.set_home_cause(msg.home_cause);
    status.set_request_id(msg.request_id);
    status.set_accepted(msg.accepted);
    status.set_charge(static_cast<float>(msg.charge));
    status.set_seconds_left(static_cast<float>(msg.seconds_left));
    status.set_way_home_m(static_cast<float>(msg.way_home_m));
    server_.set_status(record(out));
  }

  std::string record(const buzz::link::ToStation& message) {
    auto frame = buzz_onboard::framed(message.SerializeAsString());
    if (record_.is_open()) record_ << frame << std::flush;
    return frame;
  }

  rclcpp::Publisher<PilotRequest>::SharedPtr request_pub_;
  buzz_onboard::LinkServer server_;
  std::ofstream record_;
  std::string last_;
  double last_s_{-1.0};
  rclcpp::Subscription<ScanMsg>::SharedPtr scan_sub_;
  rclcpp::Subscription<FlightStatus>::SharedPtr status_sub_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LinkNode>());
  rclcpp::shutdown();
  return 0;
}
