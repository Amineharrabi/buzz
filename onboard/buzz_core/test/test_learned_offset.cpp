#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "buzz/learned_offset.hpp"

namespace {

using Offset = std::array<double, 3>;
constexpr Offset kTrue{-0.002, 0.007, 0.001};

// Ten estimates per second, like in flight.
void feed(buzz::LearnedOffset& learned, double from_s, double seconds, const Offset& offset, bool matched = true) {
  for (int i = 0; i <= static_cast<int>(std::lround(seconds * 10)); ++i) learned.add(from_s + 0.1 * i, offset, matched);
}

TEST(LearnedOffset, KnowsNothingUntilAnEstimatorHasSettled) {
  buzz::LearnedOffset learned;
  feed(learned, 10.0, 4.8, kTrue);
  EXPECT_FALSE(learned.value());
  feed(learned, 14.9, 1.0, kTrue);
  ASSERT_TRUE(learned.value());
  EXPECT_NEAR((*learned.value())[1], kTrue[1], 1e-9);
}

TEST(LearnedOffset, ARestartKeepsWhatWasLearnedAndDoesNotListenToTheNewOneAtOnce) {
  buzz::LearnedOffset learned;
  feed(learned, 0.0, 20.0, kTrue);
  learned.restart();
  feed(learned, 21.0, 4.0, {0.0, 0.0, -0.010});
  EXPECT_NEAR((*learned.value())[2], kTrue[2], 1e-9);
}

TEST(LearnedOffset, WeakVisionTeachesNothing) {
  buzz::LearnedOffset learned;
  feed(learned, 0.0, 20.0, kTrue);
  feed(learned, 20.1, 20.0, {0.0, 0.0, -0.010}, false);
  EXPECT_NEAR((*learned.value())[2], kTrue[2], 1e-9);
}

// Recorded in dock-link on 27 December 2026: a restart without a known offset settled on -0.020 to -0.025 rad/s and called its tracking good.
TEST(LearnedOffset, AnEstimatorThatHasRunAwayIsNotBelieved) {
  buzz::LearnedOffset learned;
  feed(learned, 0.0, 20.0, {0.0, 0.0, -0.021});
  EXPECT_FALSE(learned.value());
  feed(learned, 20.1, 1.0, {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0});
  EXPECT_FALSE(learned.value());
}

TEST(LearnedOffset, FollowsASensorThatWarmsUp) {
  buzz::LearnedOffset learned;
  feed(learned, 0.0, 20.0, kTrue);
  feed(learned, 20.1, 20.0, {-0.002, 0.005, 0.001});
  EXPECT_NEAR((*learned.value())[1], 0.005, 1e-4);
}

}  // namespace
