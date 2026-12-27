#include "buzz/screen.hpp"

#include <algorithm>
#include <stdexcept>

namespace buzz {

GreyPicture shrunk(const std::uint8_t* pixels, int width, int height, int step, int times) {
  if (width <= 0 || height <= 0 || step < width || times <= 0) throw std::invalid_argument("not a picture");
  GreyPicture out{width / times, height / times, {}};
  out.pixels.reserve(static_cast<std::size_t>(out.width) * static_cast<std::size_t>(out.height));
  const int area = times * times;
  for (int row = 0; row < out.height; ++row) {
    for (int column = 0; column < out.width; ++column) {
      int sum = area / 2;
      for (int y = row * times; y < (row + 1) * times; ++y) {
        const std::uint8_t* line = pixels + static_cast<std::ptrdiff_t>(y) * step + static_cast<std::ptrdiff_t>(column) * times;
        for (int x = 0; x < times; ++x) sum += line[x];
      }
      out.pixels.push_back(static_cast<std::uint8_t>(sum / area));
    }
  }
  return out;
}

GreyPicture to_grey(const std::vector<std::uint16_t>& warmth, int width, int height, const WarmthView& view) {
  if (width <= 0 || height <= 0 || warmth.size() != static_cast<std::size_t>(width) * static_cast<std::size_t>(height)) throw std::invalid_argument("not a picture");
  const auto [coldest, warmest] = std::minmax_element(warmth.begin(), warmth.end());
  const double low = *coldest, span = std::clamp(*warmest - low, 100.0 * view.least_span_k, 100.0 * view.most_span_k);
  GreyPicture out{width, height, {}};
  out.pixels.reserve(warmth.size());
  for (const auto pixel : warmth) out.pixels.push_back(static_cast<std::uint8_t>(std::min(255.0, 255.0 * (pixel - low) / span + 0.5)));
  return out;
}

std::vector<std::string> cut_up(const std::string& data, std::size_t most_bytes) {
  std::vector<std::string> out;
  for (std::size_t at = 0; at < data.size(); at += most_bytes) out.push_back(data.substr(at, most_bytes));
  return out;
}

}  // namespace buzz
