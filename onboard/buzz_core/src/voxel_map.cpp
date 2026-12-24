#include "buzz/voxel_map.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace buzz {
namespace {

std::vector<Cell> ball(double radius_cells) {
  std::vector<Cell> cells;
  const int r = static_cast<int>(std::floor(radius_cells));
  for (int x = -r; x <= r; ++x) {
    for (int y = -r; y <= r; ++y) {
      for (int z = -r; z <= r; ++z) {
        if (x * x + y * y + z * z <= radius_cells * radius_cells + 1e-9) cells.push_back({x, y, z});
      }
    }
  }
  return cells;
}

}  // namespace

VoxelMap::VoxelMap(MapConfig config) : config_(config) {
  if (config_.voxel <= 0.0 || config_.hard_radius < 0.0 || config_.soft_radius < config_.hard_radius) {
    throw std::invalid_argument("voxel size and radii must be positive, and soft_radius at least hard_radius");
  }
  shape_ = {static_cast<int>(std::ceil(config_.size.x / config_.voxel)), static_cast<int>(std::ceil(config_.size.y / config_.voxel)),
            static_cast<int>(std::ceil(config_.size.z / config_.voxel))};
  const auto cells = static_cast<std::size_t>(shape_.x) * static_cast<std::size_t>(shape_.y) * static_cast<std::size_t>(shape_.z);
  evidence_.resize(cells);
  touched_.assign(cells, 0);
  hard_kernel_ = ball(config_.hard_radius / config_.voxel);
  soft_kernel_ = ball(config_.soft_radius / config_.voxel);
  restart_at({});
}

void VoxelMap::restart_at(const Vec3& centre) {
  corner_ = centre - Vec3{config_.size.x / 2, config_.size.y / 2, config_.below_start};
  above_ground_ = cell(centre + Vec3{0.0, 0.0, kOverGroundM}).z;
  evidence_.assign(evidence_.size(), kUnknown);
  spots_.assign(evidence_.size(), {});
  hard_.assign(evidence_.size(), 0);
  soft_.assign(evidence_.size(), 0);
}

void VoxelMap::add_glass(const Vec3& point, const Vec3& normal, double radius, const std::vector<Vec3>& flown) {
  const Cell middle = cell(point);
  const auto in_plane = [&](const Cell& c) {
    const Vec3 d{(c.x - middle.x) * config_.voxel, (c.y - middle.y) * config_.voxel, (c.z - middle.z) * config_.voxel};
    // Half a voxel's diagonal at most, so the sheet has no holes at any angle.
    return std::abs(d.x * normal.x + d.y * normal.y + d.z * normal.z) <= 0.75 * config_.voxel && norm(d) <= radius;
  };
  // Where the drone has flown through this plane there cannot be glass.
  std::vector<Vec3> passages;
  const auto side = [&](const Vec3& p) { return (p.x - point.x) * normal.x + (p.y - point.y) * normal.y + (p.z - point.z) * normal.z; };
  for (std::size_t i = 1; i < flown.size(); ++i) {
    const double a = side(flown[i - 1]), b = side(flown[i]);
    if ((a < 0.0) == (b < 0.0)) continue;
    const double t = a / (a - b);
    const Vec3 step = flown[i] - flown[i - 1];
    passages.push_back(flown[i - 1] + Vec3{step.x * t, step.y * t, step.z * t});
  }
  const auto free_for_sure = [&](const Vec3& p) {
    return std::any_of(passages.begin(), passages.end(), [&](const Vec3& f) { return norm(f - p) < 2.0 * config_.hard_radius; });
  };
  std::vector<Cell> open{middle};
  while (!open.empty()) {
    const Cell c = open.back();
    open.pop_back();
    if (!inside(c) || !in_plane(c) || evidence_[index(c)] == kGlass) continue;
    if (occupied(c)) {
      // The spot of light on the pane itself is part of it. Anything solid further out is its frame.
      const Vec3 d{(c.x - middle.x) * config_.voxel, (c.y - middle.y) * config_.voxel, (c.z - middle.z) * config_.voxel};
      if (norm(d) > 0.3) continue;
    }
    if (free_for_sure(centre(c))) continue;
    if (!occupied(c)) mark_near(c, 1);
    evidence_[index(c)] = kGlass;
    for (const Cell& s : {Cell{1, 0, 0}, Cell{-1, 0, 0}, Cell{0, 1, 0}, Cell{0, -1, 0}, Cell{0, 0, 1}, Cell{0, 0, -1}}) {
      open.push_back({c.x + s.x, c.y + s.y, c.z + s.z});
    }
  }
}

bool VoxelMap::inside(const Cell& c) const {
  return c.x >= 0 && c.y >= 0 && c.z >= 0 && c.x < shape_.x && c.y < shape_.y && c.z < shape_.z;
}

Cell VoxelMap::cell(const Vec3& p) const {
  const Vec3 d = p - corner_;
  return {static_cast<int>(std::floor(d.x / config_.voxel)), static_cast<int>(std::floor(d.y / config_.voxel)),
          static_cast<int>(std::floor(d.z / config_.voxel))};
}

Vec3 VoxelMap::centre(const Cell& c) const {
  return corner_ + Vec3{(c.x + 0.5) * config_.voxel, (c.y + 0.5) * config_.voxel, (c.z + 0.5) * config_.voxel};
}

Vec3 VoxelMap::surface(const Cell& c) const {
  const auto& off = spots_[index(c)].off;
  const double unit = config_.voxel / 254.0;
  return centre(c) + Vec3{off[0] * unit, off[1] * unit, off[2] * unit};
}

void VoxelMap::remember_surface(const Cell& c, const Vec3& p) {
  Spot& spot = spots_[index(c)];
  if (spot.sightings >= kSightings) return;
  ++spot.sightings;
  const Vec3 d = p - centre(c);
  const std::array<double, 3> seen{d.x, d.y, d.z};
  for (std::size_t i = 0; i < 3; ++i) {
    const double unit = seen[i] / config_.voxel * 254.0;
    spot.off[i] = static_cast<std::int8_t>(std::clamp(std::lround(spot.off[i] + (unit - spot.off[i]) / spot.sightings), -127L, 127L));
  }
}

double VoxelMap::crowding(const Cell& c) const {
  if (!inside(c)) return 1.0;
  if (squeezing_ && hard_[index(c)] > 0) return kSqueeze;
  // A flat wall fills a bit less than half of the ball around the drone.
  return std::min(1.0, 3.0 * soft_[index(c)] / static_cast<double>(soft_kernel_.size()));
}

bool VoxelMap::touching(const Cell& c) const {
  for (const Cell& s : {Cell{0, 0, 0}, Cell{1, 0, 0}, Cell{-1, 0, 0}, Cell{0, 1, 0}, Cell{0, -1, 0}, Cell{0, 0, 1}, Cell{0, 0, -1}}) {
    const Cell n{c.x + s.x, c.y + s.y, c.z + s.z};
    if (inside(n) && occupied(n)) return true;
  }
  return false;
}

void VoxelMap::mark_near(const Cell& c, int sign) {
  const auto add = [&](const std::vector<Cell>& kernel, std::vector<std::uint16_t>& counts) {
    for (const Cell& k : kernel) {
      const Cell n{c.x + k.x, c.y + k.y, c.z + k.z};
      if (inside(n)) counts[index(n)] = static_cast<std::uint16_t>(counts[index(n)] + sign);
    }
  };
  add(hard_kernel_, hard_);
  add(soft_kernel_, soft_);
}

void VoxelMap::change(const Cell& c, int delta) {
  std::int8_t& value = evidence_[index(c)];
  if (value == kGlass) return;
  if (delta < 0 && value > kFirm && pictures_ % 4 != 0) return;
  const bool before = value >= kOccupied;
  const int start = value == kUnknown ? 0 : value;
  value = static_cast<std::int8_t>(std::clamp(start + delta, static_cast<int>(kFreest), static_cast<int>(kMost)));
  const bool after = value >= kOccupied;
  if (before != after) mark_near(c, after ? 1 : -1);
}

template <typename Visit>
void VoxelMap::walk(const Vec3& from, const Vec3& to, Visit visit) const {
  Cell c = cell(from);
  const Cell last = cell(to);
  const Vec3 d = to - from;
  const std::array<double, 3> dir{d.x, d.y, d.z};
  const Vec3 rel = from - corner_;
  const std::array<double, 3> start{rel.x / config_.voxel, rel.y / config_.voxel, rel.z / config_.voxel};
  std::array<int, 3> step{};
  std::array<double, 3> next{}, delta{};
  for (std::size_t i = 0; i < 3; ++i) {
    const double cells = dir[i] / config_.voxel;
    step[i] = cells > 0 ? 1 : -1;
    delta[i] = std::abs(cells) < 1e-12 ? std::numeric_limits<double>::infinity() : 1.0 / std::abs(cells);
    const double edge = cells > 0 ? std::floor(start[i]) + 1.0 - start[i] : start[i] - std::floor(start[i]);
    next[i] = std::isinf(delta[i]) ? delta[i] : edge * delta[i];
  }
  const int most = std::abs(last.x - c.x) + std::abs(last.y - c.y) + std::abs(last.z - c.z);
  for (int n = 0; n <= most; ++n) {
    if (!visit(c)) return;
    const std::size_t axis = next[0] < next[1] ? (next[0] < next[2] ? 0 : 2) : (next[1] < next[2] ? 1 : 2);
    if (next[axis] > 1.0) return;
    (axis == 0 ? c.x : axis == 1 ? c.y : c.z) += step[axis];
    next[axis] += delta[axis];
  }
}

void VoxelMap::insert(const Vec3& origin, const std::vector<Ray>& rays, bool dusty) {
  // A voxel that was hit must not be cleared by a neighbouring ray in the same picture.
  // That is what keeps thin wires in the map.
  ++pictures_;
  touched_list_.clear();
  const auto touch = [&](const Cell& c) -> Touch& {
    std::uint32_t& place = touched_[index(c)];
    if (place == 0) {
      touched_list_.push_back({c});
      place = static_cast<std::uint32_t>(touched_list_.size());
    }
    return touched_list_[place - 1];
  };
  for (const Ray& ray : rays) {
    const Cell end = cell(ray.end);
    if (ray.hit && inside(end)) {
      ++touch(end).hits;
      remember_surface(end, ray.end);
    }
    walk(origin, ray.end, [&](const Cell& c) {
      if (!inside(c)) return false;
      if (ray.empty && !known(c)) return true;
      Touch& t = touch(c);
      ++t.crossed;
      t.seen = t.seen || !ray.empty;
      return true;
    });
  }
  for (const Touch& t : touched_list_) {
    touched_[index(t.cell)] = 0;
    const bool dust = dusty && t.hits < kSolidShare * t.crossed && norm(centre(t.cell) - origin) < kDustReachM;
    if (t.hits > 0 && !dust) change(t.cell, kHit);
    else if (t.seen || known(t.cell)) change(t.cell, -1);
  }
}

bool VoxelMap::solid_between(const Cell& a, const Cell& b) const {
  const int n = 2 * std::max({std::abs(b.x - a.x), std::abs(b.y - a.y), std::abs(b.z - a.z), 1});
  for (int i = 1; i < n; ++i) {
    const double t = static_cast<double>(i) / n;
    const Cell c{a.x + static_cast<int>(std::lround(t * (b.x - a.x))), a.y + static_cast<int>(std::lround(t * (b.y - a.y))),
                 a.z + static_cast<int>(std::lround(t * (b.z - a.z)))};
    if (!(c == a) && !(c == b) && inside(c) && occupied(c)) return true;
  }
  return false;
}

bool VoxelMap::clear_line(const Vec3& a, const Vec3& b) const {
  bool clear = true;
  walk(a, b, [&](const Cell& c) {
    clear = !blocked(c);
    return clear;
  });
  return clear && !blocked(cell(b));
}

bool VoxelMap::seen_line(const Vec3& a, const Vec3& b) const {
  bool clear = true;
  walk(a, b, [&](const Cell& c) {
    clear = !blocked(c) && known(c);
    return clear;
  });
  return clear && !blocked(cell(b)) && known(cell(b));
}

}  // namespace buzz
