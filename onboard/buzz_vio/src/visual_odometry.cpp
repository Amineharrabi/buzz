#include "buzz/visual_odometry.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <iostream>
#include <map>
#include <mutex>
#include <optional>
#include <deque>
#include <thread>

#include <glog/logging.h>

#include <okvis/ThreadedSlam.hpp>
#include <okvis/timing/Timer.hpp>
#include <okvis/ViParametersReader.hpp>

namespace buzz {
namespace {

constexpr std::int64_t kImuOverlapNs = 25'000'000;  // OKVIS wants motion data 20 ms past each picture
constexpr std::size_t kMostWaiting = 2;               // the picture in work and one more. An old position is worse than fewer of them
constexpr std::int64_t kForgottenNs = 500'000'000;    // OKVIS gives no result for some pictures, for example while it starts

okvis::ViParameters read_settings(const std::string& file) {
  okvis::ViParameters parameters;
  if (!okvis::ViParametersReader(file).getParameters(parameters)) {
    throw std::runtime_error("cannot read visual odometry settings from " + file);
  }
  return parameters;
}

// How well an offset measured at rest is known, in rad/s. It drifts a little as the drone warms up.
constexpr double kMeasuredOffset = 3.0e-4;
// On somebody's chest it never stands still, and nobody knows the offset. Then vision has to work it out in flight, so it may change this freely
// (rad/s^2 per square root of hertz, docs/decisions.md D58). With the tight value for a known offset the heading was 5 degrees off after a flight.
constexpr double kFreeOffset = 3.0e-4;

okvis::ViParameters with_offset(okvis::ViParameters parameters, const std::optional<std::array<double, 3>>& gyro_offset) {
  if (gyro_offset) {
    parameters.imu.g0 = {(*gyro_offset)[0], (*gyro_offset)[1], (*gyro_offset)[2]};
    parameters.imu.sigma_bg = kMeasuredOffset;
  } else {
    parameters.imu.sigma_gw_c = kFreeOffset;
  }
  return parameters;
}

okvis::Time to_time(std::int64_t ns) {
  okvis::Time time;
  time.fromNSec(static_cast<std::uint64_t>(ns));
  return time;
}

cv::Mat copy(const GreyImage& image) {
  return cv::Mat(image.height, image.width, CV_8UC1, const_cast<std::uint8_t*>(image.pixels)).clone();
}

Tracking convert(okvis::TrackingQuality quality) {
  switch (quality) {
    case okvis::TrackingQuality::Good: return Tracking::kGood;
    case okvis::TrackingQuality::Marginal: return Tracking::kWeak;
    case okvis::TrackingQuality::Lost: return Tracking::kLost;
  }
  return Tracking::kLost;
}

void quiet_logs() {
  static const bool once = [] {
    FLAGS_logtostderr = true;
    FLAGS_minloglevel = google::GLOG_ERROR;  // OKVIS warns on every weak frame, which we report ourselves
    google::InitGoogleLogging("buzz_vio");
    return true;
  }();
  (void)once;
}

}  // namespace

struct VisualOdometry::Impl {
  Impl(const std::string& settings_file, const std::string& vocabulary_dir, Callback on_estimate, bool wait,
       const std::optional<std::array<double, 3>>& gyro_offset)
      : parameters(with_offset(read_settings(settings_file), gyro_offset)), slam(parameters, vocabulary_dir), callback(std::move(on_estimate)), every_frame(wait) {
    slam.setBlocking(wait);
    slam.setOptimisedGraphCallback([this](const okvis::State& state, const okvis::TrackingState& tracking, const auto&, const auto&) {
      publish(state, tracking);
    });
    worker = std::thread([this] {
      while (running) {
        wait_for_work();
        if (running && !slam.processFrame()) std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
    });
  }

  // Asking OKVIS for work is expensive when there is none, so sleep until a picture and the motion data around it are in.
  void wait_for_work() {
    std::unique_lock lock(work_mutex);
    work.wait_for(lock, std::chrono::milliseconds(200), [this] { return !running || (!waiting.empty() && newest_imu >= waiting.front() + kImuOverlapNs); });
  }

  void imu_arrived(std::int64_t stamp) {
    const std::lock_guard lock(work_mutex);
    newest_imu = stamp;
    if (!waiting.empty() && stamp >= waiting.front() + kImuOverlapNs) work.notify_one();
  }

  // True if OKVIS is so far behind that this picture would only make its next answers older.
  bool too_busy(std::int64_t stamp) {
    const std::lock_guard lock(work_mutex);
    while (!waiting.empty() && waiting.front() < stamp - kForgottenNs) waiting.pop_front();
    return !every_frame && waiting.size() >= kMostWaiting;
  }

  void picture_arrived(std::int64_t stamp) {
    const std::lock_guard lock(work_mutex);
    waiting.push_back(stamp);
    if (newest_imu >= waiting.front() + kImuOverlapNs) work.notify_one();
  }

  void picture_done(std::int64_t stamp) {
    const std::lock_guard lock(work_mutex);
    while (!waiting.empty() && waiting.front() <= stamp) waiting.pop_front();
  }

  ~Impl() {
    running = false;
    work.notify_one();
    worker.join();
    slam.stopThreading();
    // For tuning: where the time went, step by step.
    if (std::getenv("BUZZ_VIO_TIMING") != nullptr) okvis::timing::Timing::print(std::cerr);
  }

  void publish(const okvis::State& state, const okvis::TrackingState& tracking) {
    picture_done(static_cast<std::int64_t>(state.timestamp.toNSec()));
    // OKVIS starts at an arbitrary heading. Turn and shift its frame so ours begins at the drone.
    if (!world_from_okvis) {
      const Eigen::Vector3d nose = state.T_WS.C() * Eigen::Vector3d::UnitX();
      const Eigen::Quaterniond turn(Eigen::AngleAxisd(-std::atan2(nose.y(), nose.x()), Eigen::Vector3d::UnitZ()));
      world_from_okvis = okvis::kinematics::Transformation(-(turn * state.T_WS.r()), turn);
    }
    const okvis::kinematics::Transformation pose = *world_from_okvis * state.T_WS;
    const Eigen::Vector3d velocity = world_from_okvis->C() * state.v_W;
    const Eigen::Quaterniond q = pose.q().normalized();
    OdometryEstimate out;
    out.stamp_ns = static_cast<std::int64_t>(state.timestamp.toNSec());
    out.position = {pose.r().x(), pose.r().y(), pose.r().z()};
    out.velocity = {velocity.x(), velocity.y(), velocity.z()};
    out.orientation = {q.w(), q.x(), q.y(), q.z()};
    out.body_rate = {state.omega_S.x(), state.omega_S.y(), state.omega_S.z()};
    out.tracking = convert(tracking.trackingQuality);
    callback(out);
  }

  okvis::ViParameters parameters;
  okvis::ThreadedSlam slam;
  Callback callback;
  const bool every_frame;
  std::optional<okvis::kinematics::Transformation> world_from_okvis;
  std::atomic_bool running{true};
  std::mutex work_mutex;
  std::condition_variable work;
  std::deque<std::int64_t> waiting;  // pictures handed over but not finished
  std::int64_t newest_imu{0};
  std::thread worker;
};

VisualOdometry::VisualOdometry(const std::string& settings_file, const std::string& vocabulary_dir, Callback callback,
                               bool wait_for_every_frame, const std::optional<std::array<double, 3>>& gyro_offset) {
  quiet_logs();
  impl_ = std::make_unique<Impl>(settings_file, vocabulary_dir, std::move(callback), wait_for_every_frame, gyro_offset);
}

VisualOdometry::~VisualOdometry() = default;

void VisualOdometry::add_imu(std::int64_t stamp_ns, const std::array<double, 3>& acceleration, const std::array<double, 3>& body_rate) {
  impl_->slam.addImuMeasurement(to_time(stamp_ns), {acceleration[0], acceleration[1], acceleration[2]},
                                {body_rate[0], body_rate[1], body_rate[2]});
  impl_->imu_arrived(stamp_ns);
}

bool VisualOdometry::add_stereo(std::int64_t stamp_ns, const GreyImage& left, const GreyImage& right) {
  if (impl_->too_busy(stamp_ns) || !impl_->slam.addImages(to_time(stamp_ns), {{0, copy(left)}, {1, copy(right)}})) return false;
  impl_->picture_arrived(stamp_ns);
  return true;
}

}  // namespace buzz
