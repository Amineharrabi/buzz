#include "buzz/trail.hpp"

#include <algorithm>
#include <limits>

namespace buzz {

void Trail::add(const Vec3& position, bool trusted) {
  if (!is_finite(position)) return;
  if (!crumbs_.empty() && norm(position - crumbs_.back().position) < spacing_m_) {
    crumbs_.back().trusted = crumbs_.back().trusted && trusted;
    return;
  }
  // Skip the last few crumbs: they are always close.
  const double skip = 2.0 * loop_m_ / spacing_m_ + 1.0;
  const auto recent = static_cast<std::size_t>(skip);
  for (std::size_t i = 0; trusted && i + recent < crumbs_.size(); ++i) {
    if (crumbs_[i].trusted && norm(crumbs_[i].position - position) < loop_m_) {
      crumbs_.resize(i + 1);
      break;
    }
  }
  crumbs_.push_back({position, trusted});
}

std::vector<Vec3> Trail::way_home() const {
  std::vector<Vec3> path;
  for (auto it = crumbs_.rbegin(); it != crumbs_.rend(); ++it) path.push_back(it->position);
  return path;
}

std::vector<Vec3> Trail::way_to_trusted(double margin_m) const {
  std::vector<Vec3> path;
  double inside = 0.0;
  for (auto it = crumbs_.rbegin(); it != crumbs_.rend(); ++it) {
    if (!path.empty() && it->trusted) inside += norm(it->position - path.back());
    path.push_back(it->position);
    if (it->trusted && inside >= margin_m) break;
  }
  return path;
}

void Trail::rewind_to(const Vec3& position) {
  if (crumbs_.empty()) return;
  std::size_t best = 0;
  double best_distance = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < crumbs_.size(); ++i) {
    const double d = norm(crumbs_[i].position - position);
    if (d <= best_distance) {
      best_distance = d;
      best = i;
    }
  }
  crumbs_.resize(best + 1);
}

double Trail::length() const {
  double total = 0.0;
  for (std::size_t i = 1; i < crumbs_.size(); ++i) total += norm(crumbs_[i].position - crumbs_[i - 1].position);
  return total;
}

}  // namespace buzz
