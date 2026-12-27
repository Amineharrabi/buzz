#include <gtest/gtest.h>

#include <stdexcept>

#include "buzz/screen.hpp"

TEST(Screen, EveryPixelIsTheMeanOfThoseItReplaces) {
  // Two rows of five bytes, of which the last one is no picture any more.
  const std::vector<std::uint8_t> pixels{0, 10, 200, 202, 99, 20, 30, 204, 206, 99};
  const auto small = buzz::shrunk(pixels.data(), 4, 2, 5, 2);
  EXPECT_EQ(small.width, 2);
  EXPECT_EQ(small.height, 1);
  EXPECT_EQ(small.pixels, (std::vector<std::uint8_t>{15, 203}));
}

TEST(Screen, WhatDoesNotFillAPixelIsCutOff) {
  const std::vector<std::uint8_t> pixels(5 * 3, 7);
  const auto small = buzz::shrunk(pixels.data(), 5, 3, 5, 2);
  EXPECT_EQ(small.width, 2);
  EXPECT_EQ(small.height, 1);
}

TEST(Screen, RefusesWhatIsNoPicture) {
  EXPECT_THROW(buzz::shrunk(nullptr, 0, 0, 0, 2), std::invalid_argument);
  EXPECT_THROW(buzz::to_grey({1, 2, 3}, 2, 2), std::invalid_argument);
}

TEST(Screen, AnEvenlyWarmRoomLooksEven) {
  const auto grey = buzz::to_grey({1500, 1510, 1505, 1495}, 2, 2);  // 0.15 K of noise
  for (const auto pixel : grey.pixels) EXPECT_LT(pixel, 6);
}

TEST(Screen, SomethingWarmStandsOut) {
  const auto grey = buzz::to_grey({1500, 1500, 1500, 2400}, 2, 2);  // 9 K, like the faintest thing to be found
  EXPECT_LT(grey.pixels[0], 6);
  EXPECT_GT(grey.pixels[3], 200);
}

TEST(Screen, AnEmberDoesNotHideTheRest) {
  const auto grey = buzz::to_grey({1500, 2400, 7500, 1500}, 2, 2);
  EXPECT_EQ(grey.pixels[2], 255);
  EXPECT_GT(grey.pixels[1], 60);
}

TEST(Screen, PartsAddUpToThePicture) {
  const std::string data = "abcdefgh";
  const auto parts = buzz::cut_up(data, 3);
  ASSERT_EQ(parts.size(), 3U);
  EXPECT_EQ(parts[0] + parts[1] + parts[2], data);
  EXPECT_TRUE(buzz::cut_up("", 3).empty());
}
