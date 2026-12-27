// Runs visual odometry and passes it to PX4 while it can be trusted. All decisions live in buzz_core.
#include <array>
#include <atomic>
#include <map>
#include <chrono>
#include <future>
#include <memory>
#include <mutex>
#include <string>

#include <buzz_msgs/msg/flight_status.hpp>
#include <buzz_msgs/msg/marker.hpp>
#include <buzz_msgs/msg/vision_status.hpp>
#include <px4_msgs/msg/distance_sensor.hpp>
#include <px4_msgs/msg/sensor_optical_flow.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "buzz/gyro_offset.hpp"
#include "buzz/learned_offset.hpp"
#include "buzz/vision_gate.hpp"
#include "buzz/visual_odometry.hpp"
#include "px4.hpp"

namespace {

using px4_msgs::msg::DistanceSensor;
using px4_msgs::msg::SensorOpticalFlow;
using px4_msgs::msg::VehicleOdometry;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::Imu;

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
// An estimator without matches keeps integrating the motion sensor, and its idea of its own speed runs away.
constexpr double kRestartAfterS = 1.5;
constexpr double kRestartAgainS = 4.0;
constexpr double kWaitForRestS = 5.0;  // on a walking person the drone may never stand still

std::int64_t stamp_ns(const builtin_interfaces::msg::Time& t) { return std::int64_t{t.sec} * 1'000'000'000 + t.nanosec; }

class VisionNode : public rclcpp::Node {
 public:
  VisionNode() : Node("vision") {
    settings_ = declare_parameter<std::string>("settings", "/opt/buzz_vio/share/buzz_100.yaml");
    vocabulary_ = declare_parameter<std::string>("vocabulary", "/opt/buzz_vio/share");
    use_every_ = static_cast<int>(declare_parameter("use_every", 1));
    feed_ = declare_parameter("feed", true);  // false only measures, while PX4 flies on simulator truth
    auto options = rclcpp::SubscriptionOptions();
    options.callback_group = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    const auto image_qos = rclcpp::QoS(3).best_effort();
    imu_sub_ = create_subscription<Imu>("/drone/imu", rclcpp::QoS(200), [this](Imu::ConstSharedPtr m) { on_imu(*m); }, options);
    left_sub_ = create_subscription<Image>("/drone/stereo/left", image_qos, [this](Image::ConstSharedPtr m) { on_image(m, true); }, options);
    right_sub_ = create_subscription<Image>("/drone/stereo/right", image_qos, [this](Image::ConstSharedPtr m) { on_image(m, false); }, options);
    autopilot_sub_ = create_subscription<VehicleOdometry>(
        buzz_onboard::versioned<VehicleOdometry>("/fmu/out/vehicle_odometry"), buzz_onboard::px4_qos(),
        [this](VehicleOdometry::ConstSharedPtr m) {
          const std::lock_guard lock(mutex_);
          autopilot_.add(static_cast<double>(m->timestamp_sample) * 1e-6, buzz_onboard::pose_enu(*m));
        }, options);
    range_sub_ = create_subscription<DistanceSensor>(
        "/fmu/in/distance_sensor", buzz_onboard::px4_qos(), [this](DistanceSensor::ConstSharedPtr m) {
          const std::lock_guard lock(mutex_);
          flow_.on_range(static_cast<double>(m->timestamp) * 1e-6, m->signal_quality > 0 ? m->current_distance : 0.0);
        }, options);
    flow_sub_ = create_subscription<SensorOpticalFlow>("/fmu/in/sensor_optical_flow", buzz_onboard::px4_qos(),
                                                       [this](SensorOpticalFlow::ConstSharedPtr m) { on_flow(*m); }, options);
    // Above the ledge on the operator's chest the range sensor reads 6 cm. Anywhere else that means the drone has landed, and vision is cut off.
    flight_sub_ = create_subscription<buzz_msgs::msg::FlightStatus>("/onboard/flight_status", 5, [this](buzz_msgs::msg::FlightStatus::ConstSharedPtr m) {
      const std::lock_guard lock(mutex_);
      gate_.set_docking(m->phase == "docking");
    }, options);
    marker_sub_ = create_subscription<buzz_msgs::msg::Marker>("/onboard/marker", 10, [this](buzz_msgs::msg::Marker::ConstSharedPtr) {
      const std::lock_guard lock(mutex_);
      gate_.see_marker(now_s_);
    }, options);
    odometry_pub_ = create_publisher<VehicleOdometry>("/fmu/in/vehicle_visual_odometry", buzz_onboard::px4_qos());
    status_pub_ = create_publisher<buzz_msgs::msg::VisionStatus>("/onboard/vision", 5);
  }

 private:
  // Stopping the old estimator and loading a new one takes half a second or more. That happens in the background:
  // the flow sensor must be watched all the time, above all while vision is lost.
  void start_estimator() {
    const int run = ++run_;
    const auto known = known_offset();
    if (known) RCLCPP_INFO(get_logger(), "starts with a gyro offset of %.5f %.5f %.5f rad/s", (*known)[0], (*known)[1], (*known)[2]);
    starting_ = std::async(std::launch::async, [this, run, known, old = std::shared_ptr(std::move(estimator_))]() mutable {
      old.reset();
      return std::make_unique<buzz::VisualOdometry>(settings_, vocabulary_, [this, run](const buzz::OdometryEstimate& e) { on_estimate(run, e); },
                                                    false, known);
    });
  }

  // What the next estimator starts from: what the last ones have worked out in flight, or else what was measured at rest. Empty if there is neither.
  std::optional<std::array<double, 3>> known_offset() {
    const std::lock_guard lock(mutex_);
    learned_offset_.restart();
    return learned_offset_.value() ? learned_offset_.value() : gyro_offset_.value();
  }

  void take_started_estimator() {
    if (starting_.valid() && starting_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) estimator_ = starting_.get();
  }

  // Vision starts once the gyro offset is known, or without it if the drone never stands still.
  void prepare_estimator(const Imu& msg) {
    const double now = buzz_onboard::seconds(msg.header.stamp);
    if (first_imu_s_ < 0.0) first_imu_s_ = now;
    const auto& a = msg.linear_acceleration;
    const auto& w = msg.angular_velocity;
    gyro_offset_.add(now, {a.x, a.y, a.z}, {w.x, w.y, w.z});
    if (!gyro_offset_.value() && now - first_imu_s_ < kWaitForRestS) return;
    if (const auto& o = gyro_offset_.value()) {
      RCLCPP_INFO(get_logger(), "gyro offset at rest: %.5f %.5f %.5f rad/s", (*o)[0], (*o)[1], (*o)[2]);
    } else {
      RCLCPP_WARN(get_logger(), "never stood still, so vision has to work out the gyro offset in flight");
    }
    start_estimator();
  }

  void on_flow(const SensorOpticalFlow& m) {
    const std::lock_guard lock(mutex_);
    flow_.on_flow({static_cast<double>(m.timestamp_sample) * 1e-6, m.integration_timespan_us * 1e-6, m.pixel_flow[0], m.pixel_flow[1],
                   m.delta_angle[0], m.delta_angle[1], m.delta_angle[2], m.quality});
  }

  void on_imu(const Imu& msg) {
    const auto& a = msg.linear_acceleration;
    const auto& w = msg.angular_velocity;
    take_started_estimator();
    if (!estimator_ && !starting_.valid()) prepare_estimator(msg);
    if (estimator_) estimator_->add_imu(stamp_ns(msg.header.stamp), {a.x, a.y, a.z}, {w.x, w.y, w.z});
    const double before = now_s_;
    now_s_ = buzz_onboard::seconds(msg.header.stamp);
    if (before > 0.0 && now_s_ - before > 0.012) ++imu_gaps_;
    if (now_s_ < before) ++imu_disorder_;
    log_health();
    if (now_s_ - last_tick_s_ < 0.1) return;
    last_tick_s_ = now_s_;
    bool restart = false;
    {
      const std::lock_guard lock(mutex_);
      gate_.on_tick(now_s_, flow_);
      const bool lost = gate_.vision_lost() && was_good_;
      log_loss();
      if (!lost) lost_since_s_ = -1.0;
      else if (lost_since_s_ < 0.0) lost_since_s_ = now_s_;
      if (now_s_ - last_status_s_ >= 0.1) publish_status();
      restart = lost && now_s_ - lost_since_s_ > kRestartAfterS && now_s_ - last_restart_s_ > kRestartAgainS && !starting_.valid();
      if (restart) {
        last_restart_s_ = now_s_;
        gate_.forget();
        ++restarts_;
      }
    }
    if (restart) start_estimator();
  }

  // One line every two seconds, enough to tell a starved estimator from a blind one.
  void log_health() {
    if (now_s_ - last_health_s_ < 2.0) return;
    last_health_s_ = now_s_;
    RCLCPP_INFO(get_logger(), "t=%.1f pairs=%d dropped=%d good=%d weak=%d lost=%d imu_gaps=%d imu_disorder=%d restarts=%d arrival=%.0f latency=%.0f ms", now_s_.load(),
                pairs_, dropped_.load(), seen_[0].load(), seen_[1].load(), seen_[2].load(), imu_gaps_, imu_disorder_, restarts_, arrival_ms_, latency_ms_.load());
  }

  // Call with the mutex held.
  void log_loss() {
    const bool lost = gate_.vision_lost();
    if (lost && !lost_logged_) {
      RCLCPP_WARN(get_logger(), "t=%.2f lost by %s: last estimate %.0f ms late, %.2f m from where it should be", now_s_.load(),
                  std::string(gate_.cause()).c_str(), latency_ms_.load(), gate_.jump_m());
    }
    lost_logged_ = lost;
  }

  void on_image(const Image::ConstSharedPtr& msg, bool is_left) {
    const std::int64_t stamp = stamp_ns(msg->header.stamp);
    auto& mine = is_left ? left_ : right_;
    const auto& other = is_left ? right_ : left_;
    mine = msg;
    if (!estimator_ || !other || stamp_ns(other->header.stamp) != stamp || ++pairs_ % use_every_ != 0) return;
    arrival_ms_ = 0.9 * arrival_ms_ + 0.1 * (now_s_ - static_cast<double>(stamp) * 1e-9) * 1e3;
    double sum = 0.0;
    std::size_t count = 0;
    for (std::size_t i = 0; i < left_->data.size(); i += 97, ++count) sum += left_->data[i];
    brightness_ = count > 0 ? sum / static_cast<double>(count) : 0.0;
    const auto view = [](const Image& m) { return buzz::GreyImage{m.data.data(), static_cast<int>(m.width), static_cast<int>(m.height)}; };
    if (!estimator_->add_stereo(stamp, view(*left_), view(*right_))) ++dropped_;
  }

  // Runs on the estimator's thread.
  void on_estimate(int run, const buzz::OdometryEstimate& e) {
    if (run != run_) return;
    buzz::VisionEstimate in;
    in.time_s = static_cast<double>(e.stamp_ns) * 1e-9;
    in.pose = {{e.position[0], e.position[1], e.position[2]}, {e.orientation[0], e.orientation[1], e.orientation[2], e.orientation[3]}};
    in.velocity = {e.velocity[0], e.velocity[1], e.velocity[2]};
    in.matched_enough = e.tracking == buzz::Tracking::kGood;
    in.barely_matched = e.tracking == buzz::Tracking::kWeak;
    ++seen_[in.matched_enough ? 0 : in.barely_matched ? 1 : 2];
    const std::lock_guard lock(mutex_);
    learned_offset_.add(in.time_s, e.gyro_offset, in.matched_enough);
    in.age_s = now_s_ - in.time_s;
    latency_ms_ = in.age_s * 1e3;
    const auto out = gate_.on_estimate(in, autopilot_, flow_);
    was_good_ = was_good_ || !gate_.vision_lost();
    log_loss();
    if (out && feed_) publish_odometry(*out);
    publish_status();
  }

  void publish_odometry(const buzz::VisionOutput& out) {
    const auto p = buzz::swap_enu_ned(out.pose.position);
    const auto v = buzz::swap_enu_ned(out.velocity);
    const auto q = buzz::swap_enu_ned(out.pose.attitude);
    VehicleOdometry msg;
    msg.timestamp = static_cast<std::uint64_t>(now_s_ * 1e6);
    msg.timestamp_sample = static_cast<std::uint64_t>(out.time_s * 1e6);
    // There is no true north indoors, so the heading at the start counts as north. PX4 refuses to control
    // the heading if the frame is declared as "forward-right-down with an arbitrary heading" instead.
    msg.pose_frame = VehicleOdometry::POSE_FRAME_NED;
    msg.position = {static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z)};
    msg.q = {static_cast<float>(q.w), static_cast<float>(q.x), static_cast<float>(q.y), static_cast<float>(q.z)};
    msg.velocity_frame = VehicleOdometry::VELOCITY_FRAME_NED;
    msg.velocity = {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
    msg.angular_velocity = {kNaN, kNaN, kNaN};
    msg.position_variance = {1e-4F, 1e-4F, 1e-4F};
    msg.orientation_variance = {1e-4F, 1e-4F, 1e-4F};
    msg.velocity_variance = {1e-3F, 1e-3F, 1e-3F};
    msg.reset_counter = static_cast<std::uint8_t>(out.resets);
    odometry_pub_->publish(msg);
  }

  void publish_status() {
    last_status_s_ = now_s_;
    buzz_msgs::msg::VisionStatus msg;
    msg.time_s = now_s_;
    msg.trust = std::string(buzz::to_string(gate_.trust()));
    msg.feeding = gate_.feeding();
    msg.flow_works = flow_.works(now_s_);
    msg.slid_m = gate_.slid_m();
    msg.resets = gate_.resets();
    msg.restarts = restarts_;
    msg.brightness = brightness_;
    msg.latency_ms = latency_ms_;
    msg.frames_dropped = dropped_;
    status_pub_->publish(msg);
  }

  std::string settings_, vocabulary_;
  int use_every_{1};
  bool feed_{true};
  std::atomic_int run_{0};
  buzz::GyroOffset gyro_offset_;        // at rest, before the first start
  buzz::LearnedOffset learned_offset_;  // by vision, in flight
  double first_imu_s_{-1.0};
  std::unique_ptr<buzz::VisualOdometry> estimator_;  // empty while a new one starts
  std::mutex mutex_;  // guards everything the estimator's thread shares with the ROS callbacks
  buzz::VisionGate gate_;
  buzz::PoseHistory autopilot_;
  buzz::FlowWitness flow_;
  std::atomic<double> now_s_{0.0};
  std::atomic<double> brightness_{128.0};
  std::atomic_int dropped_{0};
  std::array<std::atomic_int, 3> seen_{};  // estimates by quality: good, weak, lost
  std::atomic<double> latency_ms_{0.0};
  double last_tick_s_{0.0}, last_status_s_{0.0}, lost_since_s_{-1.0}, last_health_s_{0.0}, last_restart_s_{-1e9};
  int imu_gaps_{0}, imu_disorder_{0};
  double arrival_ms_{0.0};  // how old pictures are when they get here
  bool was_good_{false};
  bool lost_logged_{true};
  int restarts_{0};
  int pairs_{0};
  Image::ConstSharedPtr left_, right_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<Image>::SharedPtr left_sub_, right_sub_;
  rclcpp::Subscription<VehicleOdometry>::SharedPtr autopilot_sub_;
  rclcpp::Subscription<DistanceSensor>::SharedPtr range_sub_;
  rclcpp::Subscription<SensorOpticalFlow>::SharedPtr flow_sub_;
  rclcpp::Subscription<buzz_msgs::msg::FlightStatus>::SharedPtr flight_sub_;
  rclcpp::Subscription<buzz_msgs::msg::Marker>::SharedPtr marker_sub_;
  rclcpp::Publisher<VehicleOdometry>::SharedPtr odometry_pub_;
  rclcpp::Publisher<buzz_msgs::msg::VisionStatus>::SharedPtr status_pub_;
  std::future<std::unique_ptr<buzz::VisualOdometry>> starting_;  // last, so that it is waited for before the rest goes
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VisionNode>());
  rclcpp::shutdown();
}
