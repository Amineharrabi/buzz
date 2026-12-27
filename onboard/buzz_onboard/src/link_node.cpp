// Translates between the drone's own messages and interfaces/link.proto, which the station speaks.
// It runs on its own: without it, or without a station, the drone flies all the same.
#include <atomic>
#include <cstring>
#include <fstream>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <turbojpeg.h>
#include <zlib.h>

#include <buzz_msgs/msg/flight_status.hpp>
#include <buzz_msgs/msg/operator.hpp>
#include <buzz_msgs/msg/pilot_request.hpp>
#include <buzz_msgs/msg/scan.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "buzz/screen.hpp"
#include "link.pb.h"
#include "px4.hpp"
#include "radio_port.hpp"

namespace {

using FlightStatus = buzz_msgs::msg::FlightStatus;
using PilotRequest = buzz_msgs::msg::PilotRequest;
using ScanMsg = buzz_msgs::msg::Scan;
using OperatorMsg = buzz_msgs::msg::Operator;
using Image = sensor_msgs::msg::Image;
using Kind = buzz::link::Picture::Kind;

constexpr double kStatusPeriodS = 0.5;
constexpr auto kFilmPeriod = std::chrono::milliseconds(200);  // 5 pictures per second at most
constexpr int kJpegQuality = 40;
constexpr std::size_t kPartBytes = 1100;       // with everything around it, one packet of the radio
constexpr double kLittleRoom = 19000.0;        // bytes per second. With less, a camera picture is sent at half the size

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

class Jpeg {
 public:
  Jpeg() : handle_(tjInitCompress()) {}
  Jpeg(const Jpeg&) = delete;
  Jpeg& operator=(const Jpeg&) = delete;
  ~Jpeg() {
    tjFree(out_);
    tjDestroy(handle_);
  }
  // Empty if it does not work out.
  std::string of(const buzz::GreyPicture& picture) {
    unsigned long size = 0;
    tjFree(out_);
    out_ = nullptr;
    if (tjCompress2(handle_, picture.pixels.data(), picture.width, 0, picture.height, TJPF_GRAY, &out_, &size, TJSAMP_GRAY, kJpegQuality, 0) != 0) return {};
    return {reinterpret_cast<const char*>(out_), size};
  }

 private:
  tjhandle handle_;
  unsigned char* out_{nullptr};
};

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
    film_timer_ = rclcpp::create_timer(this, std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME), kFilmPeriod, [this] { film(); });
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
    return buzz_onboard::Heard{{have.next(), have.beyond(), have.station(), have.drone(), have.picture()}, [this, msg, where, show = in.show()] {
      show_ = show;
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
    scan.set_warm(msg.warm.data(), msg.warm.size());
    // Numbered here and not by the pilot: a number that is missing would stop the map for good.
    radio_.add_scan([&](std::uint32_t number) {
      scan.set_seq(number);
      return record(out);
    });
  }

  // The drone only looks at its pictures while somebody else does: that saves power and radio.
  void film() {
    const Kind kind = show_;
    if (kind != filming_) {
      filming_ = kind;
      image_.reset();
      image_sub_.reset();
      const char* topic = kind == buzz::link::Picture::VIDEO ? "/drone/stereo/left" : kind == buzz::link::Picture::THERMAL ? "/drone/thermal" : nullptr;
      if (topic != nullptr) image_sub_ = create_subscription<Image>(topic, rclcpp::QoS(1).best_effort(), [this](Image::ConstSharedPtr msg) { image_ = std::move(msg); });
    }
    if (!image_) return;
    const auto room = radio_.room_for_picture();
    if (!room) return;
    const auto jpeg = jpeg_.of(kind == buzz::link::Picture::VIDEO ? camera_picture(*image_, *room) : thermal_picture(*image_));
    if (!jpeg.empty()) send(jpeg, kind, buzz_onboard::seconds(image_->header.stamp));
    image_.reset();  // the same one twice is of no use
  }

  static buzz::GreyPicture camera_picture(const Image& image, double room) {
    if (image.encoding != "mono8" || image.data.size() < static_cast<std::size_t>(image.step) * image.height) return {};
    return buzz::shrunk(image.data.data(), static_cast<int>(image.width), static_cast<int>(image.height), static_cast<int>(image.step), room < kLittleRoom ? 4 : 2);
  }

  static buzz::GreyPicture thermal_picture(const Image& image) {
    std::vector<std::uint16_t> warmth(static_cast<std::size_t>(image.width) * image.height);
    if (image.encoding != "mono16" || image.data.size() != warmth.size() * sizeof(std::uint16_t)) return {};
    std::memcpy(warmth.data(), image.data.data(), image.data.size());
    return buzz::to_grey(warmth, static_cast<int>(image.width), static_cast<int>(image.height));
  }

  void send(const std::string& jpeg, Kind kind, double taken_s) {
    const auto parts = buzz::cut_up(jpeg, kPartBytes);
    std::vector<std::string> packets;
    ++pictures_;
    for (std::size_t i = 0; i < parts.size(); ++i) {
      buzz::link::ToStation out;
      auto& picture = *out.mutable_picture();
      picture.set_number(pictures_);
      picture.set_time_s(taken_s);
      picture.set_kind(kind);
      picture.set_part(static_cast<std::uint32_t>(i));
      picture.set_parts(static_cast<std::uint32_t>(parts.size()));
      picture.set_data(parts[i]);
      out.set_drone(start_);
      packets.push_back(out.SerializeAsString());  // not recorded: that would be 30 kB per second
    }
    radio_.set_picture(pictures_, std::move(packets));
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
  std::atomic<Kind> show_{buzz::link::Picture::NONE};  // what somebody is looking at. Written by the radio's thread
  Kind filming_{buzz::link::Picture::NONE};
  std::uint32_t pictures_{0};
  Jpeg jpeg_;
  Image::ConstSharedPtr image_;  // the newest one that has not been sent
  buzz_onboard::RadioPort radio_;
  std::ofstream record_;
  std::string last_;
  double last_s_{-1.0};
  rclcpp::Subscription<ScanMsg>::SharedPtr scan_sub_;
  rclcpp::Subscription<Image>::SharedPtr image_sub_;
  rclcpp::TimerBase::SharedPtr film_timer_;
  rclcpp::Subscription<FlightStatus>::SharedPtr status_sub_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LinkNode>());
  rclcpp::shutdown();
  return 0;
}
