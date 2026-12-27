// Makes the drone's pictures small enough for the radio and good to look at on a phone. Grey, one byte per pixel, row by row.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace buzz {

struct GreyPicture {
  int width{0};
  int height{0};
  std::vector<std::uint8_t> pixels;
};

// Every pixel is the mean of times x times pixels. What is left over at the right and at the bottom is cut off.
// step: bytes from one row to the next.
GreyPicture shrunk(const std::uint8_t* pixels, int width, int height, int step, int times);

// A thermal picture in hundredths of a kelvin. Warm is bright. It has no scale: the operator sees that something is warmer than what is
// around it, and not how warm it is.
struct WarmthView {
  double least_span_k{10.0};  // (assumed) so that the noise of an evenly warm room does not look like something
  double most_span_k{30.0};   // (assumed) so that an ember does not turn everything else black
};
GreyPicture to_grey(const std::vector<std::uint16_t>& warmth, int width, int height, const WarmthView& view = {});

// Cuts a compressed picture into parts that each fit into one packet of the radio.
std::vector<std::string> cut_up(const std::string& data, std::size_t most_bytes);

}  // namespace buzz
