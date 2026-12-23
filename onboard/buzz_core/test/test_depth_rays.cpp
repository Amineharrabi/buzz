#include <gtest/gtest.h>

#include <limits>
#include <random>

#include "buzz/depth_rays.hpp"

using buzz::DepthCamera;
using buzz::make_rays;
using buzz::Vec3;

namespace {

std::vector<float> flat(const DepthCamera& c, float d) { return std::vector<float>(static_cast<std::size_t>(c.width * c.height), d); }

}  // namespace

TEST(DepthRays, AFlatWallLandsOnAPlane) {
  const DepthCamera camera;
  const auto out = make_rays(camera, flat(camera, 2.0F), {{1.0, 2.0, 1.5}, {}});
  ASSERT_FALSE(out.rays.empty());
  for (const auto& ray : out.rays) {
    if (ray.hit) EXPECT_NEAR(ray.end.x, 1.0 + camera.mount.x + 2.0, 1e-6);
  }
  EXPECT_EQ(out.lost_share, 0.0);
}

TEST(DepthRays, TheLeftOfThePictureIsLeftOfTheDrone) {
  const DepthCamera camera;
  auto depth = flat(camera, std::numeric_limits<float>::quiet_NaN());
  for (int row = 0; row < 10; ++row) {
    for (int col = 0; col < 10; ++col) depth[static_cast<std::size_t>(row * camera.width + col)] = 1.0F;
  }
  const auto out = make_rays(camera, depth, {});
  ASSERT_FALSE(out.rays.empty());
  for (const auto& ray : out.rays) {
    if (ray.empty) {
      EXPECT_FALSE(ray.hit);
      EXPECT_LT(norm(ray.end - out.origin), 1.51);
      continue;
    }
    EXPECT_GT(ray.end.y, 0.5);
    EXPECT_GT(ray.end.z, 0.3);
  }
  EXPECT_GT(out.lost_share, 0.9);
}

TEST(DepthRays, FollowsTheHeadingOfTheDrone) {
  const DepthCamera camera;
  const double half = 0.5 * 1.57079632679;
  const auto out = make_rays(camera, flat(camera, 2.0F), {{}, {std::cos(half), 0.0, 0.0, std::sin(half)}});
  for (const auto& ray : out.rays) {
    if (ray.hit) EXPECT_NEAR(ray.end.y, camera.mount.x + 2.0, 1e-6);
  }
}

TEST(DepthRays, DropsDustButKeepsALoneWireInClearAir) {
  const DepthCamera camera;
  std::mt19937 random(1);
  std::uniform_real_distribution<float> chance(0.0F, 1.0F);
  auto dusty = flat(camera, 3.0F);
  for (float& d : dusty) {
    if (chance(random) < 0.12F) d = 0.3F + chance(random) * 1.2F;
  }
  const auto foggy = make_rays(camera, dusty, {});
  int false_hits = 0;
  for (const auto& ray : foggy.rays) false_hits += ray.hit && ray.end.x < 1.8 ? 1 : 0;
  EXPECT_GT(foggy.echo_share, 0.05);
  EXPECT_LT(false_hits, 0.02 * static_cast<double>(foggy.rays.size()));

  auto wire = flat(camera, 3.0F);
  for (int row = 0; row < camera.height; ++row) wire[static_cast<std::size_t>(row * camera.width + 57)] = 1.0F;
  int wire_hits = 0;
  for (const auto& ray : make_rays(camera, wire, {}).rays) wire_hits += ray.end.x < 1.2 ? 1 : 0;
  EXPECT_GT(wire_hits, 30);
}
