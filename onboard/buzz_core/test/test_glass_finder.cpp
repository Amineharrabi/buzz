#include <gtest/gtest.h>

#include <chrono>
#include <random>

#include "buzz/glass_finder.hpp"
#include "world_fixture.hpp"

using buzz::Vec3;
using buzz::VoxelMap;
using buzz::testing::Box;

namespace {

// One picture of the real camera: 106 degrees wide, 9600 pixels thinned to 2400, noisy, facing a heading.
std::vector<VoxelMap::Ray> picture(const std::vector<Box>& boxes, const std::vector<Box>& glass, const Vec3& eye, double heading) {
  static std::mt19937 random(1);
  std::normal_distribution<double> noise(0.0, 1.0);
  std::vector<VoxelMap::Ray> rays;
  const double focal = 56.0 / std::tan(1.85 / 2);
  for (double row = -42; row <= 42; row += 2) {
    for (double col = -55; col <= 55; col += 2) {
      const double length = std::sqrt(focal * focal + row * row + col * col);
      const double x = focal / length, y = -col / length;
      const Vec3 d{x * std::cos(heading) - y * std::sin(heading), x * std::sin(heading) + y * std::cos(heading), -row / length};
      double r = 5.0;
      for (const Box& b : boxes) r = std::min(r, buzz::testing::hit_distance(b, eye, d));
      for (const Box& g : glass) {
        const bool thin_in_x = g.high.x - g.low.x < g.high.y - g.low.y;
        if (std::abs(thin_in_x ? d.x : d.y) > std::cos(0.21)) r = std::min(r, buzz::testing::hit_distance(g, eye, d));
      }
      const bool hit = r < 5.0;
      if (hit) r += noise(random) * (0.005 + 0.008 * r);
      rays.push_back({eye + Vec3{d.x * r, d.y * r, d.z * r}, hit});
    }
  }
  return rays;
}

// The two rooms again, with glass in the doorway.
const std::vector<Box> kGlazedDoor{{{-0.005, 1.05, 0}, {0.005, 1.95, 2.1}}};

}  // namespace

TEST(GlassFinder, FindsAGlazedDoor) {
  for (const double distance : {0.5, 0.8, 1.1}) {
    const Vec3 eye{-distance, 1.45, 1.2};
    const auto panes = buzz::find_panes(eye, picture(buzz::testing::two_rooms(), kGlazedDoor, eye, 0.0));
    ASSERT_EQ(panes.size(), 1U) << distance;
    EXPECT_NEAR(panes[0].foot.x, 0.0, 0.06);
    EXPECT_GT(panes[0].normal.x, 0.99);
  }
}

TEST(GlassFinder, FindsItFromTheCornerOfItsEye) {
  const Vec3 eye{-0.8, 1.5, 1.2};
  EXPECT_EQ(buzz::find_panes(eye, picture(buzz::testing::two_rooms(), kGlazedDoor, eye, 0.5)).size(), 1U);
}

TEST(GlassFinder, WallsDoorsAndPillarsAreNotGlass) {
  auto boxes = buzz::testing::two_rooms();
  boxes.push_back({{-2.2, -1.2, 0}, {-1.9, -0.8, 2.6}});  // a pillar
  boxes.push_back({{-2.2, -2.2, 0}, {-1.8, -1.8, 0.6}});  // a crate
  for (double x = -3.6; x <= -0.4; x += 0.4) {
    for (double y = -2.6; y <= 2.6; y += 0.4) {
      if (x > -2.4 && x < -1.6 && y < -0.6) continue;
      for (double heading = -3.0; heading < 3.1; heading += 1.0) {
        const Vec3 eye{x, y, 1.2};
        EXPECT_TRUE(buzz::find_panes(eye, picture(boxes, {}, eye, heading)).empty()) << x << " " << y << " " << heading;
      }
    }
  }
}

TEST(GlassFinder, NeedsSeveralPictures) {
  buzz::GlassFinder finder;
  int confirmed = 0;
  for (int i = 0; i < 6; ++i) {
    const Vec3 eye{-1.0 + 0.05 * i, 1.5, 1.2};
    confirmed += static_cast<int>(finder.update(eye, picture(buzz::testing::two_rooms(), kGlazedDoor, eye, 0.0)).size());
    if (i < 2) {
      EXPECT_EQ(confirmed, 0);
    }
  }
  EXPECT_EQ(confirmed, 1);
}

TEST(GlassFinder, IsQuick) {
  const Vec3 eye{-1.0, 1.5, 1.2};
  const auto rays = picture(buzz::testing::two_rooms(), kGlazedDoor, eye, 0.0);
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < 50; ++i) buzz::find_panes(eye, rays);
  EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() / 50, 0.005);
}
