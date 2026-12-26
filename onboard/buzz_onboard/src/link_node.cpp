// Translates between the drone's own messages and interfaces/link.proto, which the station speaks.
// It runs on its own: without it, or without a station, the drone flies all the same.
#include <fstream>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <zlib.h>

#include <buzz_msgs/msg/flight_status.hpp>
#include <buzz_msgs/msg/operator.hpp>
#include <buzz_msgs/msg/pilot_request.hpp>
#include <buzz_msgs/msg/scan.hpp>
#include <rclcpp/rclcpp.hpp>

#include "link.pb.h"
#include "radio_port.hpp"

namespace {

using FlightStatus = buzz_msgs::msg::FlightStatus;
using PilotRequest = buzz_msgs::msg::PilotRequest;
using ScanMsg = buzz_msgs::msg::Scan;
using OperatorMsg = buzz_msgs::msg::Operator;

constexpr double kStatusPeriodS = 0.5;

// In a file every message is preceded by its length as 4 bytes, lowest first.
std::string framed(const std::string& message) {
  const auto n = static_cast<std::uint32_t>(message.size());
  std::string out;
  for (int shift = 0; shift < 32; shift += 8) out.push_back(static_cast<char>((n >> shift) & 0xFFU));
  return out + message;
}

OperatorMsg to_ros(const buzz::link::Operator& in) {
  OperatorMsg msg;
  msg.time_s = in.time_s();
  msg.position = {in.position().x(), in.position().y(), in.position().z()};
  msg.yaw = in.yaw();
  msg.velocity = {in.velocity().x(), in.velocity().y(), in.velocity().z()};
  msg.sigma_m = in.sigma_m();
  msg.standing = in.standing();
  msg.first_step = in.first_step();
  for (const auto& step : in.steps()) msg.steps.insert(msg.steps.end(), {step.x(), step.y(), step.z()});
  return msg;
}

// Neighbouring pixels are alike, so the steps between them pack to about 0.9 kB: a picture then fits into one packet.
std::string packed(const ScanMsg& msg) {
  std::vector<std::uint8_t> steps(msg.depth.begin(), msg.depth.end());
  for (std::size_t i = steps.size(); i-- > 1;) {
    if (i % msg.width != 0) steps[i] = static_cast<std::uint8_t>(steps[i] - steps[i - 1]);
  }
  uLongf size = compressBound(steps.size());
  std::string out(size, '\0');
  if (compress2(reinterpret_cast<Bytef*>(out.data()), &size, steps.data(), steps.size(), Z_BEST_COMPRESSION) != Z_OK) return {};
  out.resize(size);
  return out;
}

class LinkNode : public rclcpp::Node {
 public:
  LinkNode()
      : Node("link"),
        request_pub_(create_publisher<PilotRequest>("/onboard/request", 5)),
        operator_pub_(create_publisher<OperatorMsg>("/onboard/operator", 5)),
        radio_(static_cast<std::uint16_t>(declare_parameter("port", 5600)), start_, load_config(), [this](const std::string& packet) { return on_station(packet); }) {
    const auto record = declare_parameter<std::string>("record", "");
    if (!record.empty()) record_.open(record, std::ios::binary);
    scan_sub_ = create_subscription<ScanMsg>("/onboard/scan", rclcpp::QoS(50).reliable(), [this](ScanMsg::ConstSharedPtr msg) { on_scan(*msg); });
    status_sub_ = create_subscription<FlightStatus>("/onboard/flight_status", 5, [this](FlightStatus::ConstSharedPtr msg) { on_status(*msg); });
  }

 private:
  buzz::OutboxConfig load_config() {
    buzz::OutboxConfig c;
    c.goodbye_s = declare_parameter("goodbye_s", c.goodbye_s);
    return c;
  }

  // Every packet says that the station is there. A request comes again and again until the status answers it: the pilot knows its number.
  std::optional<buzz_onboard::Heard> on_station(const std::string& packet) {
    buzz::link::ToDrone in;
    if (!in.ParseFromString(packet) || !in.has_have()) return std::nullopt;
    const auto& request = in.request();
    PilotRequest msg;
    msg.id = request.id();
    msg.kind = in.has_request() ? static_cast<std::uint8_t>(request.kind()) : PilotRequest::HEARTBEAT;
    msg.goal = {request.goal().x(), request.goal().y(), request.goal().z()};
    msg.yaw = request.has_yaw() ? static_cast<double>(request.yaw()) : std::numeric_limits<double>::quiet_NaN();
    std::optional<OperatorMsg> where;
    if (in.has_operator_()) where = to_ros(in.operator_());
    const auto& have = in.have();
    return buzz_onboard::Heard{{have.next(), have.beyond(), have.station(), have.drone()}, [this, msg, where] {
      request_pub_->publish(msg);
      if (where) operator_pub_->publish(*where);
    }};
  }

  void on_scan(const ScanMsg& msg) {
    buzz::link::ToStation out;
    auto& scan = *out.mutable_scan();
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
    scan.set_packed(packed(msg));
    // Numbered here and not by the pilot: a number that is missing would stop the map for good.
    radio_.add_scan([&](std::uint32_t number) {
      scan.set_seq(number);
      return record(out);
    });
  }

  void on_status(const FlightStatus& msg) {
    const std::string now = msg.phase + msg.goal_result + msg.trust + msg.home_cause + msg.dock_phase + std::to_string(msg.request_id);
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
    status.set_next_step(msg.next_step);
    status.set_dock_phase(msg.dock_phase);
    radio_.set_status(record(out));
  }

  std::string record(buzz::link::ToStation& message) {
    message.set_drone(start_);
    auto packet = message.SerializeAsString();
    if (record_.is_open()) record_ << framed(packet) << std::flush;
    return packet;
  }

  const std::uint32_t start_{std::random_device{}() | 1U};  // see interfaces/link.proto. Never 0
  rclcpp::Publisher<PilotRequest>::SharedPtr request_pub_;
  rclcpp::Publisher<OperatorMsg>::SharedPtr operator_pub_;
  buzz_onboard::RadioPort radio_;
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
