#include "buzz/flown_web.hpp"

#include <algorithm>

namespace buzz {
namespace {

double distance_to_line(const Vec3& p, const Vec3& a, const Vec3& b) {
  const Vec3 along = b - a, to = p - a;
  const double length2 = along.x * along.x + along.y * along.y + along.z * along.z;
  const double t = length2 > 1e-12 ? std::clamp((to.x * along.x + to.y * along.y + to.z * along.z) / length2, 0.0, 1.0) : 0.0;
  return norm(to - Vec3{t * along.x, t * along.y, t * along.z});
}

}  // namespace

bool FlownWeb::open(const Vec3& a, const Vec3& b) const {
  return std::none_of(closed_.begin(), closed_.end(), [&](const Closed& c) { return distance_to_line(c.place, a, b) < c.radius_m; });
}

void FlownWeb::add(const Vec3& place, const VoxelMap& map) {
  if (!is_finite(place)) return;
  here_ = place;
  if (knots_.empty()) {
    knots_.push_back({place, 0.0});
    return;
  }
  const std::size_t before = at_;
  const double since = norm(place - knots_[before].place);
  double best = kNoWay, nearest = kNoWay;
  std::vector<std::size_t> joined;
  for (std::size_t i = 0; i < knots_.size(); ++i) {
    const double d = norm(knots_[i].place - place);
    nearest = std::min(nearest, d);
    // Around the corner it may be out of sight already, but it was just there.
    const bool possible = i == before && d < 1.5 * spacing_m_;
    if (!possible && (d > reach_m_ || !map.seen_line(place, knots_[i].place))) continue;
    joined.push_back(i);
    if (knots_[i].way_m + d < best && open(place, knots_[i].place)) {
      best = knots_[i].way_m + d;
      at_ = i;
    }
  }
  if (joined.empty()) {  // new ground, with nothing in sight: only the way it just came leads here
    joined.push_back(before);
    if (open(place, knots_[before].place)) best = knots_[before].way_m + since;
    at_ = before;
  } else if (nearest < spacing_m_) {
    return;
  }
  const std::size_t own = knots_.size();
  for (const std::size_t i : joined) knots_[i].joined.push_back(own);
  knots_.push_back({place, best, at_, std::move(joined)});
  at_ = own;
  shorten_from(own);
}

std::vector<std::size_t> FlownWeb::in_sight(const Vec3& place, const VoxelMap& map) const {
  std::vector<std::size_t> found;
  for (std::size_t i = 0; i < knots_.size(); ++i) {
    if (norm(knots_[i].place - place) <= reach_m_ && map.seen_line(place, knots_[i].place)) found.push_back(i);
  }
  return found;
}

bool FlownWeb::walk_home_to(std::uint32_t number, const Vec3& place, const VoxelMap& map) {
  if (knots_.empty() || number != next_step_ || !is_finite(place)) return false;
  ++next_step_;
  auto joined = in_sight(place, map);
  // The operator came from the last place, whether the drone has seen the way between them or not.
  if (std::find(joined.begin(), joined.end(), home_) == joined.end()) joined.push_back(home_);
  const std::size_t own = knots_.size();
  for (const std::size_t i : joined) knots_[i].joined.push_back(own);
  knots_.push_back({place, 0.0, own, std::move(joined)});
  home_ = own;
  recount();
  return true;
}

// The way from here has become shorter, and with it perhaps the way from everything beyond.
void FlownWeb::shorten_from(std::size_t first) {
  std::vector<std::size_t> todo{first};
  while (!todo.empty()) {
    const std::size_t from = todo.back();
    todo.pop_back();
    for (const std::size_t i : knots_[from].joined) {
      const double way = knots_[from].way_m + norm(knots_[i].place - knots_[from].place);
      if (way >= knots_[i].way_m - 1e-6 || !open(knots_[from].place, knots_[i].place)) continue;
      knots_[i].way_m = way;
      knots_[i].next = from;
      todo.push_back(i);
    }
  }
}

void FlownWeb::recount() {
  for (auto& knot : knots_) knot.way_m = kNoWay;
  if (knots_.empty()) return;
  knots_[home_].way_m = 0.0;
  shorten_from(home_);
}

bool FlownWeb::close(const Vec3& place, double radius_m) {
  closed_.push_back({place, radius_m});
  recount();
  return way_home_m() < kNoWay;
}

void FlownWeb::reopen() {
  closed_.clear();
  recount();
}

double FlownWeb::way_home_m() const { return knots_.empty() ? 0.0 : knots_[at_].way_m + norm(here_ - knots_[at_].place); }

std::vector<Vec3> FlownWeb::way_home() const {
  if (knots_.empty() || knots_[at_].way_m == kNoWay) return {};
  std::vector<Vec3> way{here_};
  for (std::size_t i = at_; i != home_; i = knots_[i].next) way.push_back(knots_[i].place);
  way.push_back(knots_[home_].place);
  return way;
}

}  // namespace buzz
