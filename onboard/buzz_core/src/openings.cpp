#include "buzz/openings.hpp"

#include <array>
#include <cmath>
#include <limits>

namespace buzz {
namespace {

constexpr double kPi = 3.14159265358979;
constexpr double kReach = 0.9;       // look this far to each side for the edges
constexpr double kDeep = 0.5;        // an opening is wider again this far in front and behind
constexpr double kApproach = 0.7;    // straight run before the opening
constexpr double kExit = 0.4;        // and after it
constexpr double kStraight = 0.17;   // radians. Within this, the path already crosses squarely
constexpr double kNone = std::numeric_limits<double>::infinity();

Vec3 along(const Vec3& p, const Vec3& direction, double d) {
  return {p.x + direction.x * d, p.y + direction.y * d, p.z + direction.z * d};
}
double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

// Distance to the first obstacle in a direction, or infinity.
double reach(const VoxelMap& map, const Vec3& p, const Vec3& direction) {
  for (double d = 0.05; d <= kReach; d += 0.05) {
    const Cell c = map.cell(along(p, direction, d));
    if (!map.inside(c)) return kNone;
    if (map.occupied(c)) return d;
  }
  return kNone;
}

double width(const VoxelMap& map, const Vec3& p, const Vec3& side) {
  return reach(map, p, side) + reach(map, p, {-side.x, -side.y, 0.0});
}

// A path by distance travelled.
class Line {
 public:
  explicit Line(const std::vector<Vec3>& path) : path_(path), marks_{0.0} {
    for (std::size_t i = 1; i < path.size(); ++i) marks_.push_back(marks_.back() + norm(path[i] - path[i - 1]));
  }
  double length() const { return marks_.back(); }
  double mark(std::size_t i) const { return marks_[i]; }
  Vec3 at(double s) const {
    if (s <= 0.0) return path_.front();
    for (std::size_t i = 1; i < path_.size(); ++i) {
      if (s > marks_[i]) continue;
      const double piece = marks_[i] - marks_[i - 1];
      return along(path_[i - 1], path_[i] - path_[i - 1], piece > 1e-9 ? (s - marks_[i - 1]) / piece : 1.0);
    }
    return path_.back();
  }

 private:
  const std::vector<Vec3>& path_;
  std::vector<double> marks_;
};

// The path with a straight run through the opening at distance s, or the same path if that does not fit.
std::vector<Vec3> cross_squarely(const VoxelMap& map, const std::vector<Vec3>& path, double s, Opening opening) {
  const Line line(path);
  const Vec3 at = line.at(s), before = line.at(s - kApproach);
  const Vec3 heading = line.at(s + 0.2) - line.at(s - 0.2);
  if (dot(heading, opening.normal) < 0.0) opening.normal = {-opening.normal.x, -opening.normal.y, 0.0};
  const Vec3 run = at - before;  // with its climb: glass hides from above and below too
  const double depth = dot(run, opening.normal);
  if (norm(run) < 0.35 || depth >= norm(run) * std::cos(kStraight)) return path;  // too late, or already straight
  const Vec3 middle{opening.centre.x, opening.centre.y, at.z};
  // Already close to the opening: move sideways into line, but never back up for a longer run.
  const double approach = s >= kApproach ? kApproach : std::min(kApproach, depth);
  if (approach < 0.3) return path;
  const Vec3 enter = along(middle, opening.normal, -approach), leave = along(middle, opening.normal, kExit);
  const double from = s - kApproach - 0.3, to = s + kExit + 0.3;
  if (!map.clear_line(enter, leave) || !map.clear_line(line.at(from), enter) || !map.clear_line(leave, line.at(to))) return path;
  std::vector<Vec3> out{path.front()};
  for (std::size_t i = 1; i < path.size() && line.mark(i) < from; ++i) out.push_back(path[i]);
  if (from > 0.0) out.push_back(line.at(from));
  out.push_back(enter);
  out.push_back(leave);
  if (to < line.length()) out.push_back(line.at(to));
  for (std::size_t i = 1; i + 1 < path.size(); ++i) {
    if (line.mark(i) > to) out.push_back(path[i]);
  }
  out.push_back(path.back());
  return out;
}

// Turn a rough normal square to the wall that holds the opening, by fitting a line through the wall.
Vec3 square_to_wall(const VoxelMap& map, const Vec3& centre, const Vec3& normal) {
  const Vec3 across{normal.y, -normal.x, 0.0};
  double sides = 0.0, depth = 0.0, both = 0.0, squares = 0.0;
  int n = 0;
  for (double a = -1.2; a <= 1.2; a += 0.1) {
    for (double d = -0.3; d <= 0.3; d += 0.1) {
      const Cell c = map.cell(along(along(centre, across, a), normal, d));
      if (!map.inside(c) || !map.occupied(c)) continue;
      ++n;
      sides += a;
      depth += d;
      both += a * d;
      squares += a * a;
    }
  }
  const double spread = n * squares - sides * sides;
  if (n < 6 || spread < 1e-6) return normal;
  const double slope = (n * both - sides * depth) / spread;
  const double length = std::sqrt(1.0 + slope * slope);
  return {(normal.x - slope * across.x) / length, (normal.y - slope * across.y) / length, 0.0};
}

// Measure the opening around a point. The direction is most precise when the point is in the middle.
std::optional<Opening> measure(const VoxelMap& map, const Vec3& p) {
  constexpr int kAngles = 24;
  std::array<double, kAngles> widths{};
  double least = kNone;
  int narrowest = 0;
  const auto side = [](int i) { return Vec3{std::cos(kPi * i / kAngles), std::sin(kPi * i / kAngles), 0.0}; };
  for (int i = 0; i < kAngles; ++i) {
    widths[static_cast<std::size_t>(i)] = width(map, p, side(i));
    if (widths[static_cast<std::size_t>(i)] < least) {
      least = widths[static_cast<std::size_t>(i)];
      narrowest = i;
    }
  }
  if (least == kNone) return std::nullopt;
  // Several directions measure about the same between two flat edges. The one in the middle is square to them.
  const auto similar = [&](int i) { return widths[static_cast<std::size_t>((i + 2 * kAngles) % kAngles)] <= least * 1.1 + 0.051; };
  int low = narrowest, high = narrowest;
  while (narrowest - low < kAngles / 2 && similar(low - 1)) --low;
  while (high - narrowest < kAngles / 2 && similar(high + 1)) ++high;
  const double angle = kPi * 0.5 * (low + high) / kAngles;
  const Vec3 across{std::cos(angle), std::sin(angle), 0.0}, normal{-across.y, across.x, 0.0};
  const double right = reach(map, p, across), left = reach(map, p, {-across.x, -across.y, 0.0});
  if (right == kNone || left == kNone) return std::nullopt;
  return Opening{along(p, across, (right - left) / 2.0), normal, right + left};
}

}  // namespace

std::optional<Opening> opening_at(const VoxelMap& map, const Vec3& p) {
  const auto rough = measure(map, p);
  if (!rough) return std::nullopt;
  // Move to the middle of the wall's thickness as well, then measure again.
  const auto thickness = [&](double sign) {
    const Vec3 across{rough->normal.y, -rough->normal.x, 0.0};
    double d = 0.0;
    while (d < kDeep && width(map, along(rough->centre, rough->normal, sign * (d + 0.02)), across) < rough->width + 0.2) d += 0.02;
    return d;
  };
  auto found = measure(map, along(rough->centre, rough->normal, (thickness(1.0) - thickness(-1.0)) / 2.0));
  if (!found) return std::nullopt;
  for (int i = 0; i < 2; ++i) found->normal = square_to_wall(map, found->centre, found->normal);
  const Vec3& n = found->normal;
  const Vec3 across{n.y, -n.x, 0.0};
  for (const double d : {-kDeep, kDeep}) {
    if (reach(map, found->centre, {n.x * d / kDeep, n.y * d / kDeep, 0.0}) < kDeep) return std::nullopt;  // a niche or a corner
    if (width(map, along(found->centre, n, d), across) < found->width + 0.2) return std::nullopt;         // a corridor
  }
  return found;
}

std::vector<Vec3> square_up(const VoxelMap& map, std::vector<Vec3> path) {
  if (path.size() < 2) return path;
  struct Crossing {
    double at;
    Opening opening;
  };
  std::vector<Crossing> crossings;
  const Line line(path);
  double last = -1.0;
  for (double s = 0.0; s <= line.length(); s += 0.1) {
    const auto opening = opening_at(map, line.at(s));
    if (!opening) continue;
    if (last < 0.0 || s - last > 0.25) {
      crossings.push_back({s, *opening});
    } else if (opening->width < crossings.back().opening.width) {
      crossings.back() = {s, *opening};
    }
    last = s;
  }
  // From the far end backwards, so the distances of the others stay valid.
  for (auto it = crossings.rbegin(); it != crossings.rend(); ++it) path = cross_squarely(map, path, it->at, it->opening);
  return path;
}

}  // namespace buzz
