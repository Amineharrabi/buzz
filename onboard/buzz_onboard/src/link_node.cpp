// Translates the drone's messages to interfaces/link.proto and offers them to the station.
// It runs on its own: without it, or without a station, the drone flies all the same.
#include <fstream>
#include <memory>
#include <string>

#include <buzz_msgs/msg/flight_status.hpp>
#include <buzz_msgs/msg/scan.hpp>
#include <rclcpp/rclcpp.hpp>

#include "link.pb.h"
#include "link_server.hpp"

namespace {

using FlightStatus = buzz_msgs::msg::FlightStatus;
using ScanMsg = buzz_msgs::msg::Scan;

constexpr double kStatusPeriodS = 0.5;

class LinkNode : public rclcpp::Node {
 public:
  LinkNode() : Node("link"), server_(static_cast<std::uint16_t>(declare_parameter("port", 5600))) {
    const auto record = declare_parameter<std::string>("record", "");
    if (!record.empty()) record_.open(record, std::ios::binary);
    scan_sub_ = create_subscription<ScanMsg>("/onboard/scan", rclcpp::QoS(50).reliable(), [this](ScanMsg::ConstSharedPtr msg) { on_scan(*msg); });
    status_sub_ = create_subscription<FlightStatus>("/onboard/flight_status", 5, [this](FlightStatus::ConstSharedPtr msg) { on_status(*msg); });
  }

 private:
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
    scan.set_depth(msg.depth.data(), msg.depth.size());
    server_.add_scan(record(out));
  }

  void on_status(const FlightStatus& msg) {
    const std::string now = msg.phase + msg.goal_result + msg.trust;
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
    server_.set_status(record(out));
  }

  std::string record(const buzz::link::ToStation& message) {
    auto frame = buzz_onboard::framed(message.SerializeAsString());
    if (record_.is_open()) record_ << frame << std::flush;
    return frame;
  }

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
