// Run visual odometry over a recording as fast as it goes. For tuning, never used in flight.
// Usage: vio_replay <settings.yaml> <vocabulary dir> <recording dir> <output.csv> [use every n-th frame] [gyro offset] [from s] [to s]
// The offset is x,y,z in rad/s, or "unknown". Without it, it is measured in the recording like the drone does before launch.
// From and to are simulated times. Starting in the middle shows what a restart in flight does.
#include <sys/resource.h>

#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <thread>
#include <vector>

#include "buzz/gyro_offset.hpp"
#include "buzz/visual_odometry.hpp"

namespace {

struct ImuRow {
  std::int64_t stamp_ns;
  std::array<double, 3> acceleration, body_rate;
};

std::vector<ImuRow> read_imu(const std::string& path) {
  std::ifstream file(path);
  std::vector<ImuRow> rows;
  std::string line;
  while (std::getline(file, line)) {
    ImuRow r{};
    char comma = 0;
    std::istringstream in(line);
    in >> r.stamp_ns;
    for (auto* values : {&r.acceleration, &r.body_rate}) {
      for (double& v : *values) in >> comma >> v;
    }
    if (in) rows.push_back(r);
  }
  return rows;
}

// The same way the drone measures it before launch, so a replay behaves like the flight.
std::optional<std::array<double, 3>> offset_at_rest(const std::vector<ImuRow>& imu) {
  constexpr std::int64_t kBeforeLaunchNs = 5'000'000'000;
  buzz::GyroOffset offset;
  for (const ImuRow& r : imu) {
    if (r.stamp_ns > imu.front().stamp_ns + kBeforeLaunchNs) break;
    offset.add(static_cast<double>(r.stamp_ns) * 1e-9, r.acceleration, r.body_rate);
  }
  return offset.value();
}

std::optional<std::array<double, 3>> offset_from(const std::string& words) {
  std::array<double, 3> offset{};
  char comma = 0;
  std::istringstream in(words);
  if (!(in >> offset[0] >> comma >> offset[1] >> comma >> offset[2])) return std::nullopt;
  return offset;
}

double cpu_seconds() {
  rusage u{};
  getrusage(RUSAGE_SELF, &u);
  const auto s = [](const timeval& t) { return static_cast<double>(t.tv_sec) + static_cast<double>(t.tv_usec) * 1e-6; };
  return s(u.ru_utime) + s(u.ru_stime);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 5) {
    std::cerr << "usage: vio_replay settings.yaml vocabulary_dir recording_dir output.csv [every] [x,y,z|unknown] [from] [to]\n";
    return 2;
  }
  const std::string folder = argv[3];
  const int every = argc > 5 ? std::stoi(argv[5]) : 1;
  const auto from_ns = static_cast<std::int64_t>((argc > 7 ? std::stod(argv[7]) : 0.0) * 1e9);
  const auto to_ns = static_cast<std::int64_t>((argc > 8 ? std::stod(argv[8]) : 1e9) * 1e9);
  const auto imu = read_imu(folder + "/imu.csv");
  std::ifstream frames(folder + "/frames.bin", std::ios::binary);
  std::int32_t size[2]{};
  frames.read(reinterpret_cast<char*>(size), sizeof(size));
  if (imu.empty() || !frames) {
    std::cerr << "no usable recording in " << folder << "\n";
    return 2;
  }
  std::ofstream out(argv[4]);
  out << "time_s,x,y,z,qw,qx,qy,qz,vx,vy,vz,tracking,gx,gy,gz\n";
  out.precision(9);
  int estimates = 0;
  double first_s = 0, last_s = 0, cpu = 0;
  const auto started = std::chrono::steady_clock::now();
  {
    buzz::VisualOdometry vio(argv[1], argv[2], [&](const buzz::OdometryEstimate& e) {
      last_s = static_cast<double>(e.stamp_ns) * 1e-9;
      if (estimates++ == 0) first_s = last_s;
      out << last_s;
      for (double v : e.position) out << ',' << v;
      for (double v : e.orientation) out << ',' << v;
      for (double v : e.velocity) out << ',' << v;
      out << ',' << static_cast<int>(e.tracking);
      for (double v : e.gyro_offset) out << ',' << v;
      out << '\n';
    }, true, argc > 6 ? offset_from(argv[6]) : offset_at_rest(imu));
    const double cpu0 = cpu_seconds();
    const std::size_t pixels = static_cast<std::size_t>(size[0]) * static_cast<std::size_t>(size[1]);
    std::vector<std::uint8_t> left(pixels), right(pixels);
    std::size_t next = 0;
    std::int64_t stamp = 0;
    for (int n = 0; frames.read(reinterpret_cast<char*>(&stamp), sizeof(stamp)); ++n) {
      frames.read(reinterpret_cast<char*>(left.data()), static_cast<std::streamsize>(pixels));
      if (!frames.read(reinterpret_cast<char*>(right.data()), static_cast<std::streamsize>(pixels))) break;
      if (stamp > to_ns) break;
      while (next < imu.size() && imu[next].stamp_ns < from_ns) ++next;
      if (n % every != 0 || stamp < from_ns + 100'000'000) continue;
      if (imu.back().stamp_ns < stamp + 50'000'000) break;  // the estimator would wait forever for the missing data
      // OKVIS needs IMU data slightly past each frame before it will use the frame.
      for (; next < imu.size() && imu[next].stamp_ns < stamp + 50'000'000; ++next) {
        vio.add_imu(imu[next].stamp_ns, imu[next].acceleration, imu[next].body_rate);
      }
      vio.add_stereo(stamp, {left.data(), size[0], size[1]}, {right.data(), size[0], size[1]});
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    cpu = cpu_seconds() - cpu0;
  }
  const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  const double flown = last_s - first_s;
  std::printf("{\"estimates\": %d, \"flown_s\": %.1f, \"wall_s\": %.1f, \"cpu_cores_at_real_time\": %.3f, \"cpu_ms_per_frame\": %.1f}\n",
              estimates, flown, wall, flown > 0 ? cpu / flown : 0.0, estimates > 0 ? 1000.0 * cpu / estimates : 0.0);
  return estimates > 0 ? 0 : 1;
}
