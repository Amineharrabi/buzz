#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <random>
#include <utility>

#include "buzz/warm_spots.hpp"

using namespace buzz;

namespace {

const DepthCamera kDepth;
const ThermalCamera kThermal;
const double kThermalFocal = kThermal.width / 2.0 / std::tan(kThermal.hfov / 2.0);
constexpr double kRoom = 20.0;  // deg C
// The part of the 56 x 43 scan that the thermal picture covers.
constexpr int kFirstCol = 16, kLastCol = 39, kFirstRow = 13, kLastRow = 29;

// Something on a wall 1 m ahead, in metres from the camera axis. Left and up are positive.
struct Warm {
  double right, left, low, high, kelvin;
};

Warm everywhere(double kelvin) { return {-9.0, 9.0, -9.0, 9.0, kelvin}; }

// Blurred by one pixel and noisy, like the simulated camera. Exact without.
ThermalPicture look(const std::vector<Warm>& things, bool real = false) {
  static std::mt19937 random(1);
  std::normal_distribution<double> noise(0.0, 0.05);
  // The share of a blurred thing that arrives at a place, along one direction.
  const auto share = [&](double from, double to, double place, double focal) {
    if (!real) return place > from && place < to ? 1.0 : 0.0;
    return 0.5 * (std::erf((to - place) * focal / std::sqrt(2.0)) - std::erf((from - place) * focal / std::sqrt(2.0)));
  };
  ThermalPicture out{0.0, {}, kThermal.width, kThermal.height, {}};
  for (int row = 0; row < out.height; ++row) {
    for (int col = 0; col < out.width; ++col) {
      const double left = (out.width / 2.0 - 0.5 - col) / kThermalFocal, up = (out.height / 2.0 - 0.5 - row) / kThermalFocal;
      double warmth = kRoom + (real ? noise(random) : 0.0);
      for (const Warm& w : things) warmth += w.kelvin * share(w.right, w.left, left, kThermalFocal) * share(w.low, w.high, up, kThermalFocal);
      out.warmth.push_back(static_cast<std::uint16_t>(std::lround(std::clamp(100.0 * warmth, 0.0, 65535.0))));
    }
  }
  return out;
}

// Warmer from right to left or from bottom to top, by so much over the whole picture.
ThermalPicture with_gradient(ThermalPicture picture, double leftwards, double upwards) {
  for (int row = 0; row < picture.height; ++row) {
    for (int col = 0; col < picture.width; ++col) {
      const double kelvin = leftwards * (1.0 - col / (picture.width - 1.0)) + upwards * (1.0 - row / (picture.height - 1.0));
      auto& value = picture.warmth[static_cast<std::size_t>(row * picture.width + col)];
      value = static_cast<std::uint16_t>(value + std::lround(100.0 * kelvin));
    }
  }
  return picture;
}

Scan scan_at(double time_s, double yaw = 0.0) { return {0, time_s, {{}, from_yaw(yaw)}, 0.0, {}}; }

std::vector<std::uint8_t> find(const ThermalPicture& picture) { return WarmSpots().find(picture, scan_at(0.0), kDepth); }

struct WarmRun {
  int row, col, count, kelvin;
  bool operator==(const WarmRun&) const = default;
};

std::vector<WarmRun> runs(const std::vector<std::uint8_t>& bytes) {
  EXPECT_EQ(bytes.size() % 4, 0U);
  std::vector<WarmRun> out;
  for (std::size_t i = 0; i + 3 < bytes.size(); i += 4) out.push_back({bytes[i], bytes[i + 1], bytes[i + 2], bytes[i + 3]});
  return out;
}

// The same run in every row that the thermal picture covers.
std::vector<WarmRun> in_all_rows(int col, int count, int kelvin) {
  std::vector<WarmRun> out;
  for (int row = kFirstRow; row <= kLastRow; ++row) out.push_back({row, col, count, kelvin});
  return out;
}

int pixels(const std::vector<WarmRun>& found) {
  int sum = 0;
  for (const WarmRun& run : found) sum += run.count;
  return sum;
}

// Row and column of the middle of everything warm.
std::pair<double, double> middle(const std::vector<WarmRun>& found) {
  double row = 0.0, col = 0.0;
  for (const WarmRun& run : found) {
    row += run.count * run.row;
    col += run.count * (run.col + (run.count - 1) / 2.0);
  }
  return {row / pixels(found), col / pixels(found)};
}

}  // namespace

TEST(WarmSpots, SaysWhichPixelsOfTheScanAreWarm) {
  // In a scan 21.1 pixels are 1 m at a distance of 1 m. So this is 4 pixels wide and 4 high, up and to the left of the middle (27.5, 21).
  const auto found = runs(find(look({{0.19, 0.38, 0.12, 0.31, 9.0}})));
  EXPECT_EQ(found, (std::vector<WarmRun>{{15, 20, 4, 9}, {16, 20, 4, 9}, {17, 20, 4, 9}, {18, 20, 4, 9}}));
}

TEST(WarmSpots, KeepsTwoThingsInOneRowApart) {
  const auto found = runs(find(look({{0.19, 0.38, -0.023, 0.023, 9.0}, {-0.38, -0.19, -0.023, 0.023, 25.0}})));
  EXPECT_EQ(found, (std::vector<WarmRun>{{21, 20, 4, 9}, {21, 32, 4, 25}}));
}

TEST(WarmSpots, TellsHowWarmTheWarmestPixelOfARunIs) {
  EXPECT_EQ(runs(find(look({{0.0, 0.38, -0.023, 0.023, 9.0}, {0.0, 0.19, -0.023, 0.023, 4.6}}))), (std::vector<WarmRun>{{21, 20, 8, 14}}));
  EXPECT_EQ(runs(find(look({{0.19, 0.38, -0.023, 0.023, 400.0}}))), (std::vector<WarmRun>{{21, 20, 4, 255}}));  // as much as fits into a byte
}

TEST(WarmSpots, NothingIsWarmOutsideTheThermalPicture) {
  EXPECT_EQ(runs(find(look({{0.38, 9.0, -9.0, 9.0, 9.0}}))), in_all_rows(kFirstCol, 4, 9));  // both go on beyond the edge
  EXPECT_EQ(runs(find(look({{-9.0, -0.38, -9.0, 9.0, 9.0}}))), in_all_rows(kLastCol - 3, 4, 9));
}

TEST(WarmSpots, OnlyWhatIsClearlyWarmerCounts) {
  EXPECT_TRUE(find(look({{0.1, 0.3, 0.1, 0.3, 6.0}})).empty());
  EXPECT_FALSE(find(look({{0.1, 0.3, 0.1, 0.3, 6.1}})).empty());
  EXPECT_TRUE(find(look({{0.1, 0.3, 0.1, 0.3, -30.0}})).empty());
}

TEST(WarmSpots, FindsWhatFillsHalfOfThePicture) {
  for (const double kelvin : {9.0, 25.0, 60.0}) {
    for (const double edge : {0.0, -0.05}) {  // exactly half, and a little more
      const auto left = runs(find(look({{edge, 9.0, -9.0, 9.0, kelvin}}, true)));
      ASSERT_EQ(left.size(), 17U) << kelvin << " " << edge;
      for (const WarmRun& run : left) {
        EXPECT_EQ(run.col, kFirstCol);
        EXPECT_NEAR(run.count, edge == 0.0 ? 12 : 13, 1);
        EXPECT_NEAR(run.kelvin, kelvin, 1.0);
      }
    }
    const auto low = runs(find(look({{-9.0, 9.0, -9.0, 0.0, kelvin}}, true)));
    ASSERT_NEAR(static_cast<double>(low.size()), 8.5, 1.0) << kelvin;
    EXPECT_NEAR(low.front().row, 21, 1);
    EXPECT_EQ(low.back().row, kLastRow);
  }
}

TEST(WarmSpots, AColdWindowDoesNotMakeTheWallWarm) {
  EXPECT_TRUE(find(look({{0.18, 9.0, -9.0, 9.0, -15.0}}, true)).empty());  // a third of the picture
  // And the wall is still what a warm thing is compared with.
  const auto found = runs(find(look({{0.18, 9.0, -9.0, 9.0, -15.0}, {-0.38, -0.19, 0.12, 0.31, 9.0}}, true)));
  ASSERT_FALSE(found.empty());
  for (const WarmRun& run : found) EXPECT_NEAR(run.kelvin, 9, 1);
}

TEST(WarmSpots, APictureThatIsWarmAllOverHasNothingThatStandsOut) {
  EXPECT_TRUE(find(look({everywhere(9.0)}, true)).empty());
  EXPECT_TRUE(find(look({everywhere(40.0)}, true)).empty());
  for (const double sun : {0.0, 9.0}) {  // a wall in the sun is not equally warm everywhere
    const auto wall = look({everywhere(sun)}, true);
    EXPECT_TRUE(find(with_gradient(wall, 4.0, 0.0)).empty());
    EXPECT_TRUE(find(with_gradient(wall, 0.0, 4.0)).empty());
    EXPECT_TRUE(find(with_gradient(wall, -2.0, -2.0)).empty());
  }
}

TEST(WarmSpots, ASunnySpotDoesNotStandOutHoweverLargeItIs) {
  for (double edge = -0.5; edge <= 0.5; edge += 0.05) EXPECT_TRUE(find(look({{edge, 9.0, -9.0, 9.0, 4.0}}, true)).empty()) << edge;
}

TEST(WarmSpots, FindsWarmThingsOnAWallInTheSun) {
  for (const double from : {-0.45, -0.1, 0.25}) {  // where the wall is coldest, in the middle, and where it is warmest
    const auto wall = with_gradient(look({{from, from + 0.2, -0.1, 0.1, 9.0}}, true), 4.0, 0.0);
    const auto found = runs(find(wall));
    EXPECT_GE(pixels(found), 9) << from;  // it is 4.2 pixels wide and high
    for (const WarmRun& run : found) {
      EXPECT_GE(run.col, 27.0 - 21.1 * (from + 0.2)) << from;
      EXPECT_LE(run.col + run.count - 1, 28.0 - 21.1 * from) << from;
    }
  }
}

TEST(WarmSpots, FindsAnEmberAsFarAsTheDepthCameraSees) {
  // 0.4 m across and 5 m away: 1.7 pixels of the scan, wherever they lie on its grid.
  for (double left = -0.3; left <= 0.3; left += 0.011) {
    for (const double up : {-0.2, -0.013, 0.17}) {
      const auto found = runs(find(look({{left, left + 0.08, up, up + 0.08, 60.0}}, true)));
      EXPECT_FALSE(found.empty()) << left << " " << up;
      EXPECT_LE(pixels(found), 9);
    }
  }
}

TEST(WarmSpots, AHotThingDoesNotSpreadToThePixelsBesideIt) {
  // The lens blurs its rim. Beside it the scan has the depth of the wall behind, and the marker would end up there. This one ends where a pixel ends.
  const auto found = runs(find(look({{0.1894, 0.3788, 0.1184, 0.3078, 60.0}}, true)));
  ASSERT_EQ(found.size(), 4U);
  for (const WarmRun& run : found) {
    EXPECT_EQ(run.col, 20);
    EXPECT_EQ(run.count, 4);
  }
}

TEST(WarmSpots, KeepsTheWarmestRunsIfThereAreTooMany) {
  std::vector<Warm> pipes;
  for (int i = 0; i < 3; ++i) pipes.push_back({-0.3 + 0.25 * i, -0.2 + 0.25 * i, -9.0, 9.0, i == 1 ? 30.0 : i == 2 ? 20.0 : 10.0});
  const auto found = runs(find(look(pipes)));  // 3 runs in each of 17 rows
  ASSERT_EQ(found.size(), 30U);
  EXPECT_EQ(std::count_if(found.begin(), found.end(), [](const WarmRun& r) { return r.kelvin == 30; }), 17);
  EXPECT_EQ(std::count_if(found.begin(), found.end(), [](const WarmRun& r) { return r.kelvin == 20; }), 13);
  const auto in_reading_order = [](const WarmRun& a, const WarmRun& b) { return a.row != b.row ? a.row < b.row : a.col < b.col; };
  EXPECT_TRUE(std::is_sorted(found.begin(), found.end(), in_reading_order));
}

TEST(WarmSpots, HeatBehindTheEdgeOfAWallDoesNotCountAsOnTheWall) {
  const auto picture = look({{0.19, 0.38, 0.12, 0.31, 9.0}});
  std::vector<float> depth(static_cast<std::size_t>(kDepth.width) * static_cast<std::size_t>(kDepth.height), 3.0F);
  const auto all = WarmSpots().find(picture, scan_at(0.0), kDepth, depth);
  EXPECT_EQ(all, find(picture));  // one surface everywhere
  const auto with_every_second_column = [&](float other) {
    auto mixed = depth;
    for (std::size_t i = 0; i < mixed.size(); i += 2) mixed[i] = other;
    return WarmSpots().find(picture, scan_at(0.0), kDepth, mixed);
  };
  EXPECT_TRUE(with_every_second_column(1.0F).empty());
  EXPECT_TRUE(with_every_second_column(std::numeric_limits<float>::infinity()).empty());  // nothing within reach behind it
  EXPECT_EQ(with_every_second_column(2.5F), all);  // a thing in front of its wall
  EXPECT_EQ(with_every_second_column(std::numeric_limits<float>::quiet_NaN()), all);  // nothing came back
  EXPECT_EQ(with_every_second_column(0.0F), all);
}

TEST(WarmSpots, FollowsTheDroneAsItTurns) {
  // Straight ahead when the thermal picture was taken. Then the drone turned left, so in the scan it is on the right.
  auto picture = look({{-0.11, 0.11, -0.11, 0.11, 25.0}});
  const auto found = runs(WarmSpots().find(picture, scan_at(0.1, 0.2), kDepth));
  ASSERT_EQ(found.size(), 5U);
  for (const WarmRun& run : found) EXPECT_NEAR(run.col + (run.count - 1) / 2.0, 27.5 + 21.1 * std::tan(0.2), 0.6);
  // The heading itself does not matter.
  picture.attitude = from_yaw(2.0);
  EXPECT_EQ(runs(WarmSpots().find(picture, scan_at(0.1, 2.2), kDepth)), found);
  // It looks somewhere else entirely, even the other way.
  EXPECT_TRUE(WarmSpots().find(picture, scan_at(0.1, 3.5), kDepth).empty());
  EXPECT_TRUE(WarmSpots().find(picture, scan_at(0.1, 2.0 + 3.14159), kDepth).empty());
}

TEST(WarmSpots, FollowsTheDroneAsItTilts) {
  const auto after = [](const ThermalPicture& picture, const Quaternion& tilt) {
    return middle(runs(WarmSpots().find(picture, {0, 0.1, {{}, tilt}, 0.0, {}}, kDepth)));
  };
  // The nose goes down, so what was straight ahead is now further up.
  const auto [row, col] = after(look({{-0.11, 0.11, -0.11, 0.11, 25.0}}), {std::cos(0.1), 0.0, std::sin(0.1), 0.0});
  EXPECT_NEAR(row, 21.0 - 21.1 * std::tan(0.2), 0.6);
  EXPECT_NEAR(col, 27.5, 0.6);
  // The left side goes up, so what was on the left is now further down.
  const auto [low, left] = after(look({{0.29, 0.51, -0.11, 0.11, 25.0}}), {std::cos(0.15), std::sin(0.15), 0.0, 0.0});
  EXPECT_NEAR(low, 21.0 + 21.1 * 0.4 * std::sin(0.3), 0.6);
  EXPECT_NEAR(left, 27.5 - 21.1 * 0.4 * std::cos(0.3), 0.6);
}

TEST(WarmSpots, AnUnknownAttitudeGivesNothing) {
  // PX4 says NaN then. Pixels at the wrong place would be worse than none.
  const Quaternion unknown{NAN, NAN, NAN, NAN};
  auto picture = look({{-0.11, 0.11, -0.11, 0.11, 25.0}});
  EXPECT_TRUE(WarmSpots().find(picture, {0, 0.0, {{}, unknown}, 0.0, {}}, kDepth).empty());
  picture.attitude = unknown;
  EXPECT_TRUE(find(picture).empty());
}

TEST(WarmSpots, KnowsTheLensOfTheDepthCamera) {
  // It is a parameter of the pilot. Behind a longer lens the same thing is further from the middle of the scan and covers more of its pixels.
  DepthCamera narrow;
  narrow.hfov = 1.2;
  const double focal = 28.0 / std::tan(0.6);
  const auto found = runs(WarmSpots().find(look({{0.19, 0.38, 0.12, 0.31, 9.0}}), scan_at(0.0), narrow));
  ASSERT_FALSE(found.empty());
  EXPECT_NEAR(middle(found).first, 21.0 - focal * 0.215, 0.6);
  EXPECT_NEAR(middle(found).second, 27.5 - focal * 0.285, 0.6);
  EXPECT_NEAR(pixels(found), focal * 0.19 * focal * 0.19, 12.0);
}

TEST(WarmSpots, IgnoresAPictureThatDoesNotBelongToTheScan) {
  const WarmSpots spots;
  auto picture = look({{-9.0, 9.0, 0.0, 9.0, 25.0}});  // the upper half, which would also be found with width and height mixed up
  picture.time_s = 10.0;
  const auto works = [&](double scan_s) { return !spots.find(picture, scan_at(scan_s), kDepth).empty(); };
  EXPECT_TRUE(works(10.29));
  EXPECT_FALSE(works(10.31));
  EXPECT_TRUE(works(9.95));  // the next one may arrive before the scan is made
  EXPECT_FALSE(works(9.69));
  auto cut = picture, turned = picture, large = picture;
  cut.warmth.pop_back();
  std::swap(turned.width, turned.height);
  large.width = 160;
  large.height = 120;
  large.warmth.resize(160 * 120, 2000);
  for (const auto& wrong : {cut, turned, large, ThermalPicture{}}) EXPECT_TRUE(spots.find(wrong, scan_at(wrong.time_s), kDepth).empty());
}

TEST(WarmSpots, RefusesAScanThatDoesNotFitIntoBytes) {
  ScanConfig large;
  large.width = 300;
  EXPECT_THROW(WarmSpots({}, large), std::invalid_argument);
}

TEST(WarmSpots, IsQuick) {
  const WarmSpots spots;
  const auto picture = look({{0.0, 9.0, -9.0, 9.0, 25.0}}, true);
  const auto scan = scan_at(0.05, 0.05);
  double quickest_s = 1.0;  // of 10 rounds, because the PC may be busy with something else
  for (int round = 0; round < 10; ++round) {
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < 20; ++i) spots.find(picture, scan, kDepth);
    quickest_s = std::min(quickest_s, std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() / 20);
  }
  RecordProperty("microseconds", std::to_string(1e6 * quickest_s));
  EXPECT_LT(quickest_s, 0.0005);
}
