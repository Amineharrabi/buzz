#include "buzz/glass_finder.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace buzz {
namespace {

constexpr double kSpot = 0.14;             // radians. Inside this cone every ray hits the pane
constexpr double kRingFrom = 0.26, kRingTo = 0.40;  // out here none does
constexpr double kFlat = 0.05;             // metres around the plane
constexpr double kNear = 0.25, kFar = 3.0;
constexpr int kDirections = 120;           // candidate directions around the horizon
constexpr int kConfirm = 3, kForget = 15;  // pictures

double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

struct Look {
  Vec3 direction;
  double range;
  bool hit;
};

// How the picture looks around one direction.
struct Spot {
  int inside{0}, flat{0}, ring{0}, ring_beyond{0};
  double distance{0.0};
};

Spot examine(const std::vector<const Look*>& looks, const Vec3& normal) {
  static const double spot = std::cos(kSpot), ring_in = std::cos(kRingFrom), ring_out = std::cos(kRingTo);
  Spot s;
  std::vector<double> depths;
  for (const Look* l : looks) {
    const double c = dot(l->direction, normal);
    if (c < spot) continue;
    ++s.inside;
    if (l->hit) depths.push_back(l->range * c);
  }
  if (s.inside < 12 || depths.size() < static_cast<std::size_t>(s.inside) * 8 / 10) return s;
  std::nth_element(depths.begin(), depths.begin() + static_cast<std::ptrdiff_t>(depths.size() / 2), depths.end());
  s.distance = depths[depths.size() / 2];
  for (const double d : depths) s.flat += std::abs(d - s.distance) < kFlat ? 1 : 0;
  for (const Look* l : looks) {
    const double c = dot(l->direction, normal);
    if (c < ring_out || c > ring_in) continue;
    ++s.ring;
    s.ring_beyond += l->range * c > s.distance + 2.0 * kFlat + 0.1 ? 1 : 0;
  }
  return s;
}

bool is_pane(const Spot& s) {
  return s.inside >= 12 && s.flat * 10 >= s.inside * 8 && s.distance >= kNear && s.distance <= kFar && s.ring >= 24 &&
         s.ring_beyond * 100 >= s.ring * 93;
}

}  // namespace

std::vector<Pane> find_panes(const Vec3& eye, const std::vector<VoxelMap::Ray>& rays) {
  // Sort the rays near the horizon by heading, so each direction only looks at its own neighbours.
  constexpr double kStep = 2.0 * std::numbers::pi / kDirections;
  static const int kSpan = static_cast<int>(std::ceil(kRingTo / kStep));
  std::vector<Look> looks;
  looks.reserve(rays.size());
  for (const auto& ray : rays) {
    if (ray.empty) continue;
    const Vec3 v = ray.end - eye;
    const double range = norm(v);
    if (range > 1e-6 && std::abs(v.z) <= range * std::sin(kRingTo)) looks.push_back({{v.x / range, v.y / range, v.z / range}, range, ray.hit});
  }
  std::array<std::vector<const Look*>, kDirections> sectors;
  for (const Look& l : looks) {
    const double heading = std::atan2(l.direction.y, l.direction.x) + 2.0 * std::numbers::pi;
    sectors[static_cast<std::size_t>(std::lround(heading / kStep)) % kDirections].push_back(&l);
  }
  std::vector<Pane> panes;
  std::vector<const Look*> around;
  for (int i = 0; i < kDirections; ++i) {
    if (sectors[static_cast<std::size_t>(i)].empty()) continue;
    around.clear();
    for (int j = i - kSpan; j <= i + kSpan; ++j) {
      const auto& sector = sectors[static_cast<std::size_t>((j + kDirections) % kDirections)];
      around.insert(around.end(), sector.begin(), sector.end());
    }
    const Vec3 normal{std::cos(i * kStep), std::sin(i * kStep), 0.0};
    const Spot s = examine(around, normal);
    if (!is_pane(s)) continue;
    // Neighbouring directions see the same pane. Keep one.
    if (!panes.empty() && dot(panes.back().normal, normal) > std::cos(3.5 * kStep)) continue;
    panes.push_back({{eye.x + normal.x * s.distance, eye.y + normal.y * s.distance, eye.z}, normal});
  }
  return panes;
}

std::vector<Pane> GlassFinder::update(const Vec3& eye, const std::vector<VoxelMap::Ray>& rays) {
  for (Suspect& s : suspects_) ++s.age;
  std::vector<Pane> confirmed;
  for (const Pane& pane : find_panes(eye, rays)) {
    const auto same = [&](const Suspect& s) {
      return dot(s.pane.normal, pane.normal) > 0.97 && std::abs(dot(pane.foot - s.pane.foot, pane.normal)) < 0.12 &&
             norm(pane.foot - s.pane.foot) < 0.4;
    };
    const auto known = std::find_if(suspects_.begin(), suspects_.end(), same);
    if (known == suspects_.end()) {
      suspects_.push_back({pane});
      continue;
    }
    known->pane = pane;
    known->age = 0;
    if (++known->sightings == kConfirm) confirmed.push_back(pane);
  }
  std::erase_if(suspects_, [](const Suspect& s) { return s.age > kForget; });
  return confirmed;
}

}  // namespace buzz
