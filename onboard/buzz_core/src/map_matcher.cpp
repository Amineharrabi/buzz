#include "buzz/map_matcher.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace buzz {
namespace {

using Four = std::array<double, 4>;
using Square = std::array<std::array<double, 4>, 4>;
using Three = std::array<std::array<double, 3>, 3>;

double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

// Inverse of a symmetric positive matrix, by Gauss-Jordan without pivoting.
Square inverse(Square a) {
  Square out{};
  for (std::size_t i = 0; i < 4; ++i) out[i][i] = 1.0;
  for (std::size_t i = 0; i < 4; ++i) {
    const double pivot = 1.0 / a[i][i];
    for (std::size_t k = 0; k < 4; ++k) {
      a[i][k] *= pivot;
      out[i][k] *= pivot;
    }
    for (std::size_t r = 0; r < 4; ++r) {
      if (r == i) continue;
      const double f = a[r][i];
      for (std::size_t k = 0; k < 4; ++k) {
        a[r][k] -= f * a[i][k];
        out[r][k] -= f * out[i][k];
      }
    }
  }
  return out;
}

Four times(const Square& a, const Four& v) {
  Four out{};
  for (std::size_t i = 0; i < 4; ++i) {
    for (std::size_t k = 0; k < 4; ++k) out[i] += a[i][k] * v[k];
  }
  return out;
}

// Eigenvalues on the diagonal of a, eigenvectors in the columns of v. Jacobi's method.
void diagonalise(Three& a, Three& v) {
  v = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
  for (int sweep = 0; sweep < 8; ++sweep) {
    if (std::abs(a[0][1]) + std::abs(a[0][2]) + std::abs(a[1][2]) < 1e-9) return;
    for (const auto& [p, q] : {std::pair<std::size_t, std::size_t>{0, 1}, {0, 2}, {1, 2}}) {
      if (std::abs(a[p][q]) < 1e-12) continue;
      const double angle = 0.5 * std::atan2(2 * a[p][q], a[q][q] - a[p][p]);
      const double c = std::cos(angle), s = std::sin(angle);
      for (std::size_t k = 0; k < 3; ++k) {
        const double x = a[k][p], y = a[k][q];
        a[k][p] = c * x - s * y;
        a[k][q] = s * x + c * y;
      }
      for (std::size_t k = 0; k < 3; ++k) {
        const double x = a[p][k], y = a[q][k];
        a[p][k] = c * x - s * y;
        a[q][k] = s * x + c * y;
      }
      for (std::size_t k = 0; k < 3; ++k) {
        const double x = v[k][p], y = v[k][q];
        v[k][p] = c * x - s * y;
        v[k][q] = s * x + c * y;
      }
    }
  }
}

}  // namespace

Vec3 FrameFix::turned(const Vec3& v) const {
  const double c = std::cos(yaw), s = std::sin(yaw);
  return {c * v.x - s * v.y, s * v.x + c * v.y, v.z};
}

Vec3 FrameFix::turned_back(const Vec3& v) const {
  const double c = std::cos(yaw), s = std::sin(yaw);
  return {c * v.x + s * v.y, -s * v.x + c * v.y, v.z};
}

Vec3 FrameFix::from_map(const Vec3& p) const { return turned_back(p - shift); }

MapMatcher::MapMatcher(MatcherConfig config) : config_(config) {
  constexpr int kReach = 3;
  for (int x = -kReach; x <= kReach; ++x) {
    for (int y = -kReach; y <= kReach; ++y) {
      for (int z = -kReach; z <= kReach; ++z) {
        if (x * x + y * y + z * z <= kReach * kReach) kernel_.push_back({x, y, z});
      }
    }
  }
  restart();
}

void MapMatcher::restart() {
  fix_ = {};
  last_.reset();
  since_lost_m_ = INFINITY;
  blind_s_ = 0.0;
  strayed_ = false;
  matched_ = false;
  spread_ = {};
  for (std::size_t i = 0; i < 4; ++i) spread_[i][i] = 1e-8;
}

void MapMatcher::moved_blindly(double seconds) {
  constexpr double kSpeedError = 0.15;  // m/s. After blind moments of 2.6 and 3.7 s the position was off by 0.3 and 0.6 m
  const double before = blind_s_;
  blind_s_ += seconds;
  strayed_ = strayed_ || astray();
  const double more = kSpeedError * kSpeedError * (blind_s_ * blind_s_ - before * before);
  for (std::size_t i = 0; i < 3; ++i) spread_[i][i] += more;
}

void MapMatcher::slid(double metres) {
  spread_[0][0] += metres * metres / 2;
  spread_[1][1] += metres * metres / 2;
  since_lost_m_ = 0.0;
}

void MapMatcher::drift_since(const Vec3& origin, Trust trust) {
  const DriftModel model = drift_of(trust);
  constexpr double kHovering = 0.005;  // even on the spot the position wanders a little
  const double far = last_ ? norm(origin - *last_) + kHovering : 0.0;
  last_ = origin;
  since_lost_m_ = trust == Trust::kLost ? 0.0 : since_lost_m_ + far;
  const double level = model.level * (trust == Trust::kLost ? 1.0 : config_.vision_drift);
  spread_[0][0] += level * level * far / 2;
  spread_[1][1] += level * level * far / 2;
  spread_[2][2] += model.height * model.height * far;
  spread_[3][3] += model.turn * model.turn * far;
}

MapMatcher::Plane MapMatcher::plane_at(const VoxelMap& map, const Cell& middle) const {
  std::vector<Vec3> spots;
  for (const Cell& k : kernel_) {
    const Cell c{middle.x + k.x, middle.y + k.y, middle.z + k.z};
    if (map.inside(c) && map.occupied(c)) spots.push_back(map.surface(c));
  }
  // Near an edge the first fit cuts the corner. Without the spots far from it, the next one lies on the larger surface.
  Plane plane = fit(spots, map.voxel());
  for (int i = 0; i < 2 && plane.valid; ++i) {
    std::erase_if(spots, [&](const Vec3& p) { return std::abs(dot(plane.normal, p - plane.middle)) > 0.6 * map.voxel(); });
    plane = fit(spots, map.voxel());
  }
  constexpr double kFlat = 0.03;  // metres
  plane.valid = plane.valid && plane.thickness < kFlat;
  return plane;
}

MapMatcher::Plane MapMatcher::fit(const std::vector<Vec3>& spots, double voxel) {
  constexpr std::size_t kLeast = 8;
  if (spots.size() < kLeast) return {};
  const double n = static_cast<double>(spots.size());
  Vec3 sum{};
  for (const Vec3& p : spots) sum = sum + p;
  const Vec3 mean{sum.x / n, sum.y / n, sum.z / n};
  Three square{};
  for (const Vec3& p : spots) {
    const std::array<double, 3> d{p.x - mean.x, p.y - mean.y, p.z - mean.z};
    for (std::size_t i = 0; i < 3; ++i) {
      for (std::size_t j = 0; j < 3; ++j) square[i][j] += d[i] * d[j] / n;
    }
  }
  Three axes{};
  diagonalise(square, axes);
  std::size_t thin = 0;
  for (std::size_t i = 1; i < 3; ++i) {
    if (square[i][i] < square[thin][thin]) thin = i;
  }
  const double second = std::min(square[(thin + 1) % 3][(thin + 1) % 3], square[(thin + 2) % 3][(thin + 2) % 3]);
  if (second < voxel * voxel) return {};  // a pole or a wire
  return {mean, {axes[0][thin], axes[1][thin], axes[2][thin]}, std::sqrt(std::max(0.0, square[thin][thin])), true};
}

void MapMatcher::skip(const Vec3& origin, Trust trust) {
  matched_ = false;
  if (trust != Trust::kLost) blind_s_ = 0.0;
  drift_since(origin, trust);
  strayed_ = strayed_ && since_lost_m_ < config_.search_within_m;
}

void MapMatcher::match(const VoxelMap& map, const Vec3& origin, const std::vector<VoxelMap::Ray>& rays, Trust trust) {
  skip(origin, trust);
  std::vector<Vec3> all;
  for (const auto& ray : rays) {
    const double far = norm(ray.end - origin);
    if (ray.hit && far >= config_.nearest_m && far <= config_.furthest_m) all.push_back(ray.end - origin);
  }
  if (static_cast<int>(all.size()) < config_.least_matches) return;
  const std::size_t stride = std::max<std::size_t>(1, all.size() / static_cast<std::size_t>(config_.points));
  std::vector<Vec3> points;
  for (std::size_t i = 0; i < all.size(); i += stride) points.push_back(all[i]);

  // The unknowns are a shift and a turn around the drone, on top of the fix so far.
  const Vec3 at = fix_.to_map(origin);
  auto best = align(map, at, points, spread_);
  const bool may_have_jumped = trust != Trust::kLost && since_lost_m_ < config_.jump_within_m;
  const auto better = [&](const std::optional<Match>& other) {
    return other && other->share >= std::max(config_.lost_below, (best ? best->share : 0.0) + config_.jump_better);
  };
  if (may_have_jumped && (!best || best->share < config_.lost_below)) {
    if (const auto jumped = align_after_a_jump(map, at, points, {}); better(jumped)) best = jumped;
  }
  if (strayed_) best = search_around(map, at, points, best);
  if (!best || best->against > best->matches) return;
  spread_ = best->spread;
  fix_.yaw = wrap_angle(fix_.yaw + best->change[3]);
  // The turn was around the drone, not around the corner of the map.
  fix_.shift = at + Vec3{best->change[0], best->change[1], best->change[2]} - fix_.turned(origin);
  matched_ = true;
}

// Compares with the likeliest place around the drone, however well its own place fits: that may be a similar one nearby.
std::optional<MapMatcher::Match> MapMatcher::search_around(const VoxelMap& map, const Vec3& at, const std::vector<Vec3>& points, const std::optional<Match>& here) {
  constexpr double kSure = 0.1;  // metres
  const double all = static_cast<double>(points.size());
  const auto there = align_after_a_jump(map, at, points, likeliest_offset(map, at, points));
  if (!there || there->share < config_.lost_below || there->matches < config_.search_least * all) return here;
  const bool better = !here || there->matches - there->against > here->matches - here->against + config_.search_better * all;
  const bool same = here && std::hypot(there->change[0] - here->change[0], there->change[1] - here->change[1]) < kSure;
  // In front of a bare wall every place along it fits as well as the next. Then the search goes on with the next picture.
  if ((better || same) && std::max(there->spread[0][0], there->spread[1][1]) < kSure * kSure) strayed_ = false;
  return better ? there : here;
}

// The same as align, but starting beside the place where the drone believes it is, and not so sure about it.
std::optional<MapMatcher::Match> MapMatcher::align_after_a_jump(const VoxelMap& map, const Vec3& at, const std::vector<Vec3>& points, const Vec3& offset) const {
  Square wide = spread_;
  for (std::size_t i = 0; i < 3; ++i) wide[i][i] += config_.jump_m * config_.jump_m;
  auto out = align(map, at + offset, points, wide);
  if (!out) return out;
  out->change[0] += offset.x;
  out->change[1] += offset.y;
  return out;
}

// Where around the drone most points would lie on something known, and fewest in free space. Of places that fit equally well,
// the nearest. As coarse as the map: align does the rest.
Vec3 MapMatcher::likeliest_offset(const VoxelMap& map, const Vec3& at, const std::vector<Vec3>& points) const {
  const FrameFix turn{fix_.yaw, {}};
  std::vector<Vec3> places;
  for (std::size_t i = 0; i < points.size(); i += 2) places.push_back(at + turn.turned(points[i]));
  const int steps = static_cast<int>(std::lround(config_.search_m / map.voxel()));
  const double per_metre = config_.search_better * static_cast<double>(places.size());
  Vec3 best{};
  double most = -INFINITY;
  for (int x = -steps; x <= steps; ++x) {
    for (int y = -steps; y <= steps; ++y) {
      const Vec3 offset{x * map.voxel(), y * map.voxel(), 0.0};
      double score = -per_metre * norm(offset);
      for (const Vec3& p : places) {
        const Cell c = map.cell(p + offset);
        score += map.occupied(c) ? 1.0 : map.known(c) ? -1.0 : 0.0;
      }
      if (score > most) {
        most = score;
        best = offset;
      }
    }
  }
  return best;
}

std::optional<MapMatcher::Match> MapMatcher::align(const VoxelMap& map, const Vec3& at, const std::vector<Vec3>& points, const Square& spread) const {
  constexpr double kUpright = 0.3;  // height of the normal of something that may be a wall
  const Square before = inverse(spread);
  Match out;
  Four& change = out.change;
  Square facts{};
  int on_walls = 0, off_walls = 0;
  std::unordered_map<std::size_t, Plane> planes;
  for (int round = 0; round < config_.rounds; ++round) {
    facts = before;
    Four pull = times(before, change);
    for (double& p : pull) p = -p;
    const double reach = round < config_.rounds / 2 ? config_.reach_m : config_.reach_end_m;
    out.matches = out.against = on_walls = off_walls = 0;
    const FrameFix turn{fix_.yaw + change[3], {}};
    for (const Vec3& point : points) {
      const Vec3 arm = turn.turned(point);
      const Vec3 p = at + arm + Vec3{change[0], change[1], change[2]};
      const Cell c = map.cell(p);
      if (!map.inside(c)) continue;
      const auto [found, fresh] = planes.try_emplace(map.index(c));
      if (fresh) found->second = plane_at(map, c);
      const Plane& plane = found->second;
      const double off = plane.valid ? dot(plane.normal, p - plane.middle) : INFINITY;
      if (std::abs(off) > reach) {
        if (!map.known(c) || map.occupied(c)) continue;
        ++out.against;
        if (!plane.valid || std::abs(plane.normal.z) < kUpright) ++off_walls;
        continue;
      }
      ++out.matches;
      if (std::abs(plane.normal.z) < kUpright) ++on_walls;
      const Four slope{plane.normal.x, plane.normal.y, plane.normal.z, plane.normal.y * arm.x - plane.normal.x * arm.y};
      const double weight = std::min(1.0, config_.point_sigma_m / std::max(1e-6, std::abs(off))) /
                            (config_.point_sigma_m * config_.point_sigma_m * config_.points_per_fact);
      for (std::size_t a = 0; a < 4; ++a) {
        pull[a] -= weight * slope[a] * off;
        for (std::size_t b = 0; b < 4; ++b) facts[a][b] += weight * slope[a] * slope[b];
      }
    }
    if (out.matches < config_.least_matches) return std::nullopt;
    const Four step = times(inverse(facts), pull);
    for (std::size_t a = 0; a < 4; ++a) change[a] += step[a];
  }
  if (norm({change[0], change[1], change[2]}) > 2.0 * config_.reach_m) return std::nullopt;
  out.spread = inverse(facts);
  constexpr int kFew = 20;
  if (on_walls + off_walls >= kFew) out.share = static_cast<double>(on_walls) / (on_walls + off_walls);
  return out;
}

}  // namespace buzz
