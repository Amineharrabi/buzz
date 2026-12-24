#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include "buzz/scan_picker.hpp"

using namespace buzz;

namespace {

const DepthCamera kCamera;
std::vector<float> flat(float d) { return std::vector<float>(static_cast<std::size_t>(kCamera.width * kCamera.height), d); }
Pose at(double x, double yaw = 0.0) { return {{x, 0.0, 1.0}, from_yaw(yaw)}; }

}  // namespace

TEST(ScanPicker, SendsWhenTheDroneMovedTurnedOrWaited) {
  ScanPicker p;
  const auto wall = flat(2.0F);
  EXPECT_TRUE(p.offer(0.0, at(0.0), kCamera, wall, false, Trust::kGood));
  EXPECT_FALSE(p.offer(0.1, at(0.5), kCamera, wall, false, Trust::kGood));  // too soon
  EXPECT_FALSE(p.offer(0.5, at(0.1), kCamera, wall, false, Trust::kGood));  // too little
  EXPECT_TRUE(p.offer(0.6, at(0.35), kCamera, wall, false, Trust::kGood));
  EXPECT_TRUE(p.offer(0.9, at(0.35, 0.3), kCamera, wall, false, Trust::kGood));
  EXPECT_FALSE(p.offer(2.0, at(0.35, 0.3), kCamera, wall, false, Trust::kGood));
  const auto last = p.offer(3.0, at(0.35, 0.3), kCamera, wall, false, Trust::kGood);
  ASSERT_TRUE(last);
  EXPECT_EQ(last->seq, 3u);  // numbers have no gaps
}

TEST(ScanPicker, ShrinksWithoutInventingSurfaces) {
  auto depth = flat(2.0F);
  const auto set = [&](int row, int col, float d) { depth[static_cast<std::size_t>(row * kCamera.width + col)] = d; };
  set(0, 0, 4.0F);  // an edge inside the first block: the nearer side wins
  set(0, 1, 4.0F);
  for (const int row : {0, 1}) {
    for (const int col : {2, 3}) set(row, col, std::numeric_limits<float>::quiet_NaN());
    for (const int col : {4, 5}) set(row, col, 9.0F);
  }
  set(0, 6, 1.98F);  // noise is averaged
  const auto scan = ScanPicker().offer(0.0, {}, kCamera, depth, false, Trust::kGood);
  ASSERT_TRUE(scan);
  ASSERT_EQ(scan->depth.size(), 56u * 43u);
  EXPECT_EQ(scan->depth[0], 100);
  EXPECT_EQ(scan->depth[1], Scan::kSilent);
  EXPECT_EQ(scan->depth[2], Scan::kClear);
  EXPECT_EQ(scan->depth[3], 100);
}

TEST(ScanPicker, LeavesDustOut) {
  auto depth = flat(3.0F);
  for (std::size_t i = 0; i < depth.size(); i += 97) depth[i] = 0.4F;
  const auto dusty = ScanPicker().offer(0.0, {}, kCamera, depth, true, Trust::kGood), clear = ScanPicker().offer(0.0, {}, kCamera, depth, false, Trust::kGood);
  EXPECT_EQ(std::count(dusty->depth.begin(), dusty->depth.end(), 150), 56 * 43);
  EXPECT_GT(std::count(clear->depth.begin(), clear->depth.end(), 20), 50);
}

TEST(ScanPicker, RefusesPicturesThatDoNotFit) {
  DepthCamera odd;
  odd.width = 100;
  EXPECT_THROW(ScanPicker().offer(0.0, {}, odd, std::vector<float>(100 * 86), false, Trust::kGood), std::invalid_argument);
}

TEST(ScanPicker, TellsHowFarThePositionMayHaveDrifted) {
  ScanPicker p;
  const auto wall = flat(2.0F);
  EXPECT_EQ(p.offer(0.0, at(0.0), kCamera, wall, false, Trust::kGood)->drift_m, 0.0);
  const auto good = p.offer(1.0, at(0.5), kCamera, wall, false, Trust::kGood);
  EXPECT_NEAR(good->drift_m, 0.026 * std::sqrt(0.5), 1e-9);
  // Vision was lost for a moment between two scans.
  EXPECT_FALSE(p.offer(1.1, at(0.6), kCamera, wall, false, Trust::kLost));
  const auto after = p.offer(1.5, at(1.0), kCamera, wall, false, Trust::kGood);
  EXPECT_GT(after->drift_m, 0.25 * std::sqrt(0.1));
  EXPECT_NEAR(p.offer(2.0, at(1.5), kCamera, wall, false, Trust::kGood)->drift_m, good->drift_m, 1e-9);  // starts anew
  p.see_slide(0.3);
  EXPECT_NEAR(p.offer(2.5, at(2.0), kCamera, wall, false, Trust::kGood)->drift_m, std::hypot(0.3, good->drift_m), 1e-9);
}
