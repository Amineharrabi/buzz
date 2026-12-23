#include <gtest/gtest.h>

#include "buzz/trail.hpp"

using buzz::Trail;
using buzz::Vec3;

TEST(Trail, LeadsBackToTheStartInReverse) {
  Trail trail;
  for (int i = 0; i <= 50; ++i) trail.add({i * 0.1, 0.0, 1.0});
  const auto home = trail.way_home();
  EXPECT_NEAR(home.front().x, 5.0, 0.21);
  EXPECT_NEAR(home.back().x, 0.0, 1e-9);
  for (std::size_t i = 1; i < home.size(); ++i) EXPECT_LE(buzz::norm(home[i] - home[i - 1]), 0.35);
}

TEST(Trail, CutsOffLoops) {
  Trail trail;
  // Out 3 m, around a 2 m square, and back to where the square began.
  for (double x = 0; x <= 3.0; x += 0.1) trail.add({x, 0, 1});
  for (double y = 0; y <= 2.0; y += 0.1) trail.add({3, y, 1});
  for (double x = 3; x <= 5.0; x += 0.1) trail.add({x, 2, 1});
  for (double y = 2; y >= 0.0; y -= 0.1) trail.add({5, y, 1});
  for (double x = 5; x >= 3.0; x -= 0.1) trail.add({x, 0, 1});
  EXPECT_LT(trail.length(), 3.6);
}

TEST(Trail, FindsTheLastTrustedPlace) {
  Trail trail;
  for (double x = 0; x <= 3.0; x += 0.1) trail.add({x, 0, 1});
  for (double x = 3.1; x <= 4.0; x += 0.1) trail.add({x, 0, 1}, false);
  const auto path = trail.way_to_trusted(0.5);
  EXPECT_NEAR(path.front().x, 4.0, 0.21);
  EXPECT_LT(path.back().x, 2.7);
  EXPECT_GT(path.back().x, 1.9);
}

TEST(Trail, RewindForgetsWhatWasFlownBack) {
  Trail trail;
  for (double x = 0; x <= 3.0; x += 0.1) trail.add({x, 0, 1});
  trail.rewind_to({1.0, 0.05, 1.0});
  EXPECT_NEAR(trail.way_home().front().x, 1.0, 0.11);
}

TEST(Trail, IgnoresBrokenPositions) {
  Trail trail;
  trail.add({0, 0, 1});
  trail.add({std::nan(""), 0, 1});
  EXPECT_EQ(trail.size(), 1U);
}
