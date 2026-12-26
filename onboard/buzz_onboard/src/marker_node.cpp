// Finds the markers of the dock in the pictures of both cameras, with the AprilTag library. Works only near the operator, to save power.
// Near the ledge each camera has another of the two small markers in view, so one camera would not do.
#include <array>
#include <chrono>
#include <map>
#include <memory>
#include <string>

extern "C" {
#include <apriltag/apriltag.h>
#include <apriltag/apriltag_pose.h>
#include <apriltag/tag36h11.h>
}

#include <buzz_msgs/msg/flight_status.hpp>
#include <buzz_msgs/msg/marker.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "buzz/docking.hpp"
#include "buzz/marker_pose.hpp"
#include "px4.hpp"

namespace {

using buzz_msgs::msg::FlightStatus;
using sensor_msgs::msg::Image;

constexpr double kPeriodS = 0.095;       // per camera. Pictures come every 50 ms
constexpr double kClearMargin = 25.0;    // how clearly a marker has to be read. Noise stays below this

struct Freed {
  void operator()(apriltag_detector_t* d) const { apriltag_detector_destroy(d); }
  void operator()(apriltag_family_t* f) const { tag36h11_destroy(f); }
};

class MarkerNode : public rclcpp::Node {
 public:
  MarkerNode() : Node("marker"), family_(tag36h11_create()), detector_(apriltag_detector_create()) {
    apriltag_detector_add_family_bits(detector_.get(), family_.get(), 1);
    // At full size a picture takes 30 ms on an idle desktop core, with 20 pictures a second. On a busy computer the markers then came too late and counted
    // as gone. This way it takes 11, and the 9 cm marker is still found from 1.3 m away. Corners are always refined at full size.
    detector_->quad_decimate = 1.5F;
    detector_->nthreads = 1;
    camera_.focal_px = declare_parameter("focal_px", camera_.focal_px);
    camera_.middle_u = declare_parameter("middle_u", camera_.middle_u);
    camera_.middle_v = declare_parameter("middle_v", camera_.middle_v);
    camera_.forward_m = declare_parameter("forward_m", camera_.forward_m);
    camera_.half_base_m = declare_parameter("half_base_m", camera_.half_base_m);
    for (const auto& marker : buzz::DockEstimateConfig{}.markers) sides_[marker.id] = marker.side_m;
    marker_pub_ = create_publisher<buzz_msgs::msg::Marker>("/onboard/marker", 10);
    status_sub_ = create_subscription<FlightStatus>("/onboard/flight_status", 5, [this](FlightStatus::ConstSharedPtr m) { watch(m->phase == "following" || m->phase == "docking"); });
  }

  ~MarkerNode() override {
    if (pictures_ > 0) RCLCPP_INFO(get_logger(), "%d pictures, %d markers, %.1f ms per picture", pictures_, found_, busy_ms_ / pictures_);
  }

 private:
  // Far from the operator the node does not even receive pictures.
  void watch(bool near) {
    if (near == (left_sub_ != nullptr)) return;
    left_sub_.reset();
    right_sub_.reset();
    if (!near) return;
    const auto qos = rclcpp::QoS(1).best_effort();
    left_sub_ = create_subscription<Image>("/drone/stereo/left", qos, [this](Image::ConstSharedPtr m) { look(*m, 0); });
    right_sub_ = create_subscription<Image>("/drone/stereo/right", qos, [this](Image::ConstSharedPtr m) { look(*m, 1); });
  }

  void look(const Image& msg, std::size_t side) {
    const double taken_s = buzz_onboard::seconds(msg.header.stamp);
    if (taken_s - last_s_[side] < kPeriodS || msg.encoding != "mono8" || msg.data.size() < std::size_t{msg.step} * msg.height) return;
    last_s_[side] = taken_s;
    const auto started = std::chrono::steady_clock::now();
    image_u8_t picture{static_cast<std::int32_t>(msg.width), static_cast<std::int32_t>(msg.height), static_cast<std::int32_t>(msg.step), const_cast<std::uint8_t*>(msg.data.data())};
    zarray_t* found = apriltag_detector_detect(detector_.get(), &picture);
    for (int i = 0; i < zarray_size(found); ++i) {
      apriltag_detection_t* marker = nullptr;
      zarray_get(found, i, &marker);
      const auto known = sides_.find(marker->id);
      if (known != sides_.end() && marker->hamming == 0 && marker->decision_margin > kClearMargin) publish(taken_s, *marker, known->second, side == 0);
    }
    apriltag_detections_destroy(found);
    busy_ms_ += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
    ++pictures_;
  }

  void publish(double taken_s, apriltag_detection_t& marker, double side_m, bool left) {
    apriltag_detection_info_t info{&marker, side_m, camera_.focal_px, camera_.focal_px, camera_.middle_u, camera_.middle_v};
    apriltag_pose_t pose{};
    estimate_tag_pose(&info, &pose);
    std::array<double, 9> turn{};
    for (std::size_t i = 0; i < 9; ++i) turn[i] = matd_get(pose.R, static_cast<unsigned>(i / 3), static_cast<unsigned>(i % 3));
    const buzz::Pose seen = buzz::marker_in_body(turn, {matd_get(pose.t, 0, 0), matd_get(pose.t, 1, 0), matd_get(pose.t, 2, 0)}, camera_, left);
    matd_destroy(pose.R);
    matd_destroy(pose.t);
    buzz_msgs::msg::Marker msg;
    msg.time_s = taken_s;
    msg.id = marker.id;
    msg.position = {seen.position.x, seen.position.y, seen.position.z};
    msg.attitude = {seen.attitude.w, seen.attitude.x, seen.attitude.y, seen.attitude.z};
    marker_pub_->publish(msg);
    ++found_;
  }

  std::unique_ptr<apriltag_family_t, Freed> family_;  // has to outlive the detector
  std::unique_ptr<apriltag_detector_t, Freed> detector_;
  buzz::MarkerCamera camera_{};
  std::map<int, double> sides_;
  std::array<double, 2> last_s_{-1.0, -1.0};
  int pictures_{0}, found_{0};
  double busy_ms_{0.0};
  rclcpp::Subscription<Image>::SharedPtr left_sub_, right_sub_;
  rclcpp::Subscription<FlightStatus>::SharedPtr status_sub_;
  rclcpp::Publisher<buzz_msgs::msg::Marker>::SharedPtr marker_pub_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MarkerNode>());
  rclcpp::shutdown();
  return 0;
}
